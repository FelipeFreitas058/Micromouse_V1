#include "maze_solver.h"
#include "motion_control.h"
#include "odometry.h"
#include "bsp_ir_sensor.h"
#include "bsp_input.h"
#include "bsp_bluetooth.h"
#include "bsp_led.h"
#include "stm32f4xx_hal.h"
#include <math.h>

/* ============================================================================
 * PARAMETROS DE CALIBRACAO E CONTROLE DE DESLOCAMENTO NOS EIXOS X / Y
 * ============================================================================ */
#define CELL_STEP_MM                 180.0f  /* Tamanho da celula (mm)                    */
#define SAMPLE_START_MM               45.0f  /* Inicio da leitura lateral na celula (mm)    */
#define SAMPLE_END_MM                 85.0f  /* Fim da leitura lateral na celula (mm)       */

#define IR_CAL_SIDE_WALL_MM           38.0f  /* Parede lateral: ~20 mm | Aberto: ~58 mm     */
#define IR_CAL_POST_TURN_OUTER_MM     45.0f  /* Compensa avanco de 30 mm apos curva de 90   */
#define IR_CAL_FRONT_WALL_MM          60.0f  /* Parede frontal (ambos FL e FR < 60 mm)      */

#define TURN_NO_WALL_ADV_MM           30.0f  /* Avanco antes de girar 90 sem parede frontal */
#define MAX_AXIS_OFFSET_MM            35.0f  /* Limite de deslocamento acumulado por eixo   */
#define SAFE_DEFAULT_SPEED_MMS       280.0f  /* Velocidade base segura (vence zona morta)   */
#define SAFE_TURN_SPEED_DPS          180.0f  /* Velocidade angular de giro (graus/s)        */

/* Timeouts simples para evitar travamento na zona morta do PID */
#define ALIGN_TIMEOUT_MS             850U    /* Tempo maximo para alinhar na parede frontal */
#define PRE_TURN_STEP_TIMEOUT_MS     600U    /* Tempo maximo para avancar os 30 mm pre-curva*/
#define TURN_TIMEOUT_MS             1500U    /* Tempo maximo para concluir giro             */
#define MOVE_TIMEOUT_MS             2500U    /* Tempo maximo para andar 1 celula (180 mm)   */

/* Indices dos eixos ortogonais do labirinto */
#define AXIS_Y                        0U     /* Norte / Sul                                 */
#define AXIS_X                        1U     /* Leste / Oeste                               */

static const int8_t  DIR_DX[4]       = {  0,  1,  0, -1 };
static const int8_t  DIR_DY[4]       = {  1,  0, -1,  0 };
static const uint8_t DIR_WALL_BIT[4] = { WALL_NORTH, WALL_EAST, WALL_SOUTH, WALL_WEST };
static const uint8_t DIR_AXIS[4]     = { AXIS_Y, AXIS_X, AXIS_Y, AXIS_X };
static const float   DIR_SIGN[4]     = {  1.0f,   1.0f,  -1.0f,  -1.0f  };

static uint8_t            maze_map[MAZE_SIZE][MAZE_SIZE];
static uint8_t            maze_open[MAZE_SIZE][MAZE_SIZE];
static Solver_State_t     solver_state       = SOLVER_IDLE;
static Wall_Follow_Rule_t follow_rule        = WALL_FOLLOW_RIGHT;

static uint8_t            curr_x             = MAZE_START_X;
static uint8_t            curr_y             = MAZE_START_Y;
static Maze_Dir_t         curr_dir           = MAZE_START_DIR;
static uint8_t            goal_x             = MAZE_GOAL_X;
static uint8_t            goal_y             = MAZE_GOAL_Y;

static Maze_Dir_t         next_dir           = MAZE_START_DIR;
static float              pending_turn_deg   = 0.0f;
static float              explore_speed_mms  = SAFE_DEFAULT_SPEED_MMS;
static uint32_t           state_enter_ms     = 0U;
static bool               is_wall_aligning   = false;
static int8_t             turn_offset_dir    = 0;

/* Estado de centralizacao independente por eixo (X e Y) */
static float              axis_offset_mm[2]  = { 0.0f, 0.0f };
static bool               axis_aligned[2]    = { false, false };

/* Leitura lateral acumulada durante o avanco na celula */
static float              move_start_dist_mm = 0.0f;
static bool               side_walls_latched = false;
static bool               latched_right      = false;
static bool               latched_left       = false;
static uint16_t           sample_cnt         = 0U;
static float              sample_sum_r_mm    = 0.0f;
static float              sample_sum_l_mm    = 0.0f;
static float              last_r_mm          = 250.0f;
static float              last_l_mm          = 250.0f;

static void Enter_State(Solver_State_t new_state) {
    solver_state   = new_state;
    state_enter_ms = HAL_GetTick();
}

static bool Is_State_TimedOut(uint32_t timeout_ms) {
    return (HAL_GetTick() - state_enter_ms) >= timeout_ms;
}

static bool Is_Front_Wall_Present(void) {
    float fl = BSP_IR_GetDistanceMM(IR_FRONT_LEFT);
    float fr = BSP_IR_GetDistanceMM(IR_FRONT_RIGHT);
    return (fl < IR_CAL_FRONT_WALL_MM && fr < IR_CAL_FRONT_WALL_MM);
}

static void Get_Active_Side_Thresholds(float *out_thresh_r, float *out_thresh_l) {
    *out_thresh_r = (turn_offset_dir < 0) ? IR_CAL_POST_TURN_OUTER_MM : IR_CAL_SIDE_WALL_MM;
    *out_thresh_l = (turn_offset_dir > 0) ? IR_CAL_POST_TURN_OUTER_MM : IR_CAL_SIDE_WALL_MM;
}

static float Get_SelectedSpeedFromDip(void) {
    uint8_t dip_mask = BSP_DIP_ReadValue() & 0x0FU;
    uint8_t active_count = 0U;

    for (uint8_t i = 0U; i < 4U; i++) {
        if ((dip_mask & (1U << i)) != 0U) {
            active_count++;
        }
    }

    switch (active_count) {
        case 1U: return 240.0f;
        case 2U: return 280.0f;
        case 3U: return 340.0f;
        case 4U: return 400.0f;
        default: return SAFE_DEFAULT_SPEED_MMS;
    }
}

static void Safe_HoldPosition(void) {
    __disable_irq();
    Motion_HoldPosition();
    __enable_irq();
}

static void Safe_AlignFront(void) {
    __disable_irq();
    Motion_AlignFrontWall();
    __enable_irq();
}

static void Safe_MoveStraight(float dist_mm, float speed_mms) {
    __disable_irq();
    Motion_MoveStraight(dist_mm, speed_mms, 0.0f);
    __enable_irq();
}

static void Safe_TurnInPlace(float deg) {
    __disable_irq();
    Motion_TurnInPlace(deg, SAFE_TURN_SPEED_DPS);
    __enable_irq();
}

static void Safe_MoveOneCell(float speed_mms) {
    move_start_dist_mm = Odom_GetTotalDistanceMM();
    side_walls_latched = false;
    latched_right      = false;
    latched_left       = false;
    sample_cnt         = 0U;
    sample_sum_r_mm    = 0.0f;
    sample_sum_l_mm    = 0.0f;

    __disable_irq();
    Motion_MoveCells(1, speed_mms, true);
    __enable_irq();
}

static void Finalize_Side_Latch(void) {
    if (side_walls_latched) {
        return;
    }

    float thresh_r = IR_CAL_SIDE_WALL_MM;
    float thresh_l = IR_CAL_SIDE_WALL_MM;
    Get_Active_Side_Thresholds(&thresh_r, &thresh_l);

    if (sample_cnt > 0U) {
        last_r_mm = sample_sum_r_mm / (float)sample_cnt;
        last_l_mm = sample_sum_l_mm / (float)sample_cnt;
    } else {
        last_r_mm = BSP_IR_GetDistanceMM(IR_RIGHT_45);
        last_l_mm = BSP_IR_GetDistanceMM(IR_LEFT_45);
    }

    latched_right      = (last_r_mm < thresh_r);
    latched_left       = (last_l_mm < thresh_l);
    side_walls_latched = true;
}

static void Register_Wall(uint8_t x, uint8_t y, Maze_Dir_t dir) {
    maze_map[y][x] |= DIR_WALL_BIT[dir];

    int8_t nx = (int8_t)x + DIR_DX[dir];
    int8_t ny = (int8_t)y + DIR_DY[dir];

    if (nx >= 0 && nx < MAZE_SIZE && ny >= 0 && ny < MAZE_SIZE) {
        Maze_Dir_t opp_dir = (Maze_Dir_t)((dir + 2U) % 4U);
        maze_map[ny][nx] |= DIR_WALL_BIT[opp_dir];
    }
}

static void Register_OpenPassage(uint8_t x, uint8_t y, Maze_Dir_t dir) {
    maze_open[y][x] |= DIR_WALL_BIT[dir];
    maze_map[y][x]  &= (uint8_t)(~DIR_WALL_BIT[dir]);

    int8_t nx = (int8_t)x + DIR_DX[dir];
    int8_t ny = (int8_t)y + DIR_DY[dir];

    if (nx >= 0 && nx < MAZE_SIZE && ny >= 0 && ny < MAZE_SIZE) {
        Maze_Dir_t opp_dir = (Maze_Dir_t)((dir + 2U) % 4U);
        maze_open[ny][nx] |= DIR_WALL_BIT[opp_dir];
        maze_map[ny][nx]  &= (uint8_t)(~DIR_WALL_BIT[opp_dir]);
    }
}

static void Sense_And_Map_CurrentCell(bool *out_front, bool *out_right, bool *out_left) {
    Maze_Dir_t dir_front = curr_dir;
    Maze_Dir_t dir_right = (Maze_Dir_t)((curr_dir + 1U) % 4U);
    Maze_Dir_t dir_left  = (Maze_Dir_t)((curr_dir + 3U) % 4U);

    Maze_Dir_t start_back_dir = (Maze_Dir_t)((MAZE_START_DIR + 2U) % 4U);
    bool is_start_exit = (curr_x == MAZE_START_X && curr_y == MAZE_START_Y && dir_front == start_back_dir);

    bool front = Is_Front_Wall_Present() || is_start_exit;
    bool right = false;
    bool left  = false;

    if (side_walls_latched) {
        right = latched_right;
        left  = latched_left;
    } else {
        last_r_mm = BSP_IR_GetDistanceMM(IR_RIGHT_45);
        last_l_mm = BSP_IR_GetDistanceMM(IR_LEFT_45);
        right     = (last_r_mm < IR_CAL_SIDE_WALL_MM);
        left      = (last_l_mm < IR_CAL_SIDE_WALL_MM);
    }

    /* Passagens ja atravessadas fisicamente prevalecem como abertas */
    uint8_t known_open = maze_open[curr_y][curr_x];
    if ((known_open & DIR_WALL_BIT[dir_front]) != 0U) front = false;
    if ((known_open & DIR_WALL_BIT[dir_right]) != 0U) right = false;
    if ((known_open & DIR_WALL_BIT[dir_left])  != 0U) left  = false;

    maze_map[curr_y][curr_x] |= CELL_VISITED;

    if (front) Register_Wall(curr_x, curr_y, dir_front);
    if (right) Register_Wall(curr_x, curr_y, dir_right);
    if (left)  Register_Wall(curr_x, curr_y, dir_left);

    *out_front = front;
    *out_right = right;
    *out_left  = left;
}

static Maze_Dir_t Decide_Next_Direction(bool w_front, bool w_right, bool w_left, float *out_turn_deg) {
    Maze_Dir_t dir_front = curr_dir;
    Maze_Dir_t dir_right = (Maze_Dir_t)((curr_dir + 1U) % 4U);
    Maze_Dir_t dir_left  = (Maze_Dir_t)((curr_dir + 3U) % 4U);
    Maze_Dir_t dir_back  = (Maze_Dir_t)((curr_dir + 2U) % 4U);

    if (follow_rule == WALL_FOLLOW_RIGHT) {
        if (!w_right) { *out_turn_deg = -90.0f; return dir_right; }
        if (!w_front) { *out_turn_deg =   0.0f; return dir_front; }
        if (!w_left)  { *out_turn_deg =  90.0f; return dir_left;  }
        *out_turn_deg = 180.0f;
        return dir_back;
    } else {
        if (!w_left)  { *out_turn_deg =  90.0f; return dir_left;  }
        if (!w_front) { *out_turn_deg =   0.0f; return dir_front; }
        if (!w_right) { *out_turn_deg = -90.0f; return dir_right; }
        *out_turn_deg = 180.0f;
        return dir_back;
    }
}

void MazeSolver_Init(Wall_Follow_Rule_t rule) {
    follow_rule        = rule;
    solver_state       = SOLVER_IDLE;
    side_walls_latched = false;
    is_wall_aligning   = false;
    turn_offset_dir    = 0;
    axis_offset_mm[0]  = 0.0f;
    axis_offset_mm[1]  = 0.0f;
    axis_aligned[0]    = false;
    axis_aligned[1]    = false;
    explore_speed_mms  = Get_SelectedSpeedFromDip();

    for (uint8_t y = 0; y < MAZE_SIZE; y++) {
        for (uint8_t x = 0; x < MAZE_SIZE; x++) {
            maze_map[y][x]  = 0U;
            maze_open[y][x] = 0U;
        }
    }
}

void MazeSolver_Start(uint8_t start_x, uint8_t start_y, Maze_Dir_t start_dir,
                      uint8_t target_x, uint8_t target_y) {
    for (uint8_t y = 0; y < MAZE_SIZE; y++) {
        for (uint8_t x = 0; x < MAZE_SIZE; x++) {
            maze_map[y][x]  = 0U;
            maze_open[y][x] = 0U;
        }
    }

    curr_x             = (start_x < MAZE_SIZE) ? start_x : 0U;
    curr_y             = (start_y < MAZE_SIZE) ? start_y : 0U;
    curr_dir           = start_dir;
    goal_x             = (target_x < MAZE_SIZE) ? target_x : (MAZE_SIZE - 1U);
    goal_y             = (target_y < MAZE_SIZE) ? target_y : (MAZE_SIZE - 1U);
    side_walls_latched = false;
    is_wall_aligning   = false;
    turn_offset_dir    = 0;
    axis_offset_mm[0]  = 0.0f;
    axis_offset_mm[1]  = 0.0f;
    axis_aligned[0]    = false;
    axis_aligned[1]    = false;
    explore_speed_mms  = Get_SelectedSpeedFromDip();

    Maze_Dir_t back_dir = (Maze_Dir_t)((curr_dir + 2U) % 4U);
    Register_Wall(curr_x, curr_y, back_dir);

    BSP_BT_Printf("SOLVER: (%u,%u) -> (%u,%u) | Vel=%.0f mm/s\r\n",
                  curr_x, curr_y, goal_x, goal_y, explore_speed_mms);
    solver_state = SOLVER_SENSE_AND_DECIDE;
}

void MazeSolver_Stop(void) {
    solver_state = SOLVER_IDLE;
}

void MazeSolver_Tick(void) {
    switch (solver_state) {
        case SOLVER_IDLE:
        case SOLVER_GOAL_REACHED:
        case SOLVER_ERROR_STOP:
            return;

        case SOLVER_SENSE_AND_DECIDE: {
            bool w_front = false, w_right = false, w_left = false;
            Sense_And_Map_CurrentCell(&w_front, &w_right, &w_left);

            BSP_BT_Printf("Cel (%u,%u) D=%u | F=%u R=%u L=%u | Off(X=%.0f,Y=%.0f)\r\n",
                          curr_x, curr_y, (unsigned)curr_dir,
                          w_front ? 1U : 0U, w_right ? 1U : 0U, w_left ? 1U : 0U,
                          axis_offset_mm[AXIS_X], axis_offset_mm[AXIS_Y]);

            if (curr_x == goal_x && curr_y == goal_y) {
                Safe_HoldPosition();
                BSP_LED_SetPattern(COLOR_GREEN, LED_MODE_SOLID, 500);
                BSP_BT_Printf("CHEGADA em (%u,%u)!\r\n", curr_x, curr_y);
                MazeSolver_PrintMapBT();
                solver_state = SOLVER_GOAL_REACHED;
                return;
            }

            next_dir = Decide_Next_Direction(w_front, w_right, w_left, &pending_turn_deg);

            float abs_turn  = fabsf(pending_turn_deg);
            bool is_90_turn = (abs_turn > 45.0f && abs_turn < 135.0f);

            if (pending_turn_deg != 0.0f && w_front) {
                /* Alinha na parede frontal -> centraliza o eixo atual (X ou Y) */
                turn_offset_dir  = 0;
                is_wall_aligning = true;
                Safe_AlignFront();
                Enter_State(SOLVER_ALIGN_FRONT);
            } else if (is_90_turn && !w_front) {
                uint8_t ax           = DIR_AXIS[curr_dir];
                float   signed_step  = DIR_SIGN[curr_dir] * TURN_NO_WALL_ADV_MM;
                float   projected_mm = axis_offset_mm[ax] + signed_step;

                /* So incrementa 30 mm se esse eixo nao ultrapassar o limite acumulado */
                if (fabsf(projected_mm) <= MAX_AXIS_OFFSET_MM) {
                    axis_offset_mm[ax] = projected_mm;
                    axis_aligned[ax]   = (fabsf(projected_mm) < 1.0f);
                    turn_offset_dir    = (pending_turn_deg < 0.0f) ? -1 : 1;
                    is_wall_aligning   = false;
                    Safe_MoveStraight(TURN_NO_WALL_ADV_MM, explore_speed_mms);
                    Enter_State(SOLVER_ALIGN_FRONT);
                } else {
                    /* Eixo ja deslocado 30 mm nessa direcao: gira no lugar sem incrementar */
                    turn_offset_dir  = 0;
                    is_wall_aligning = false;
                    Safe_TurnInPlace(pending_turn_deg);
                    Enter_State(SOLVER_TURNING);
                }
            } else if (pending_turn_deg != 0.0f) {
                /* Meia-volta (180 graus) sem parede frontal: gira no lugar sem alterar offsets */
                turn_offset_dir  = 0;
                is_wall_aligning = false;
                Safe_TurnInPlace(pending_turn_deg);
                Enter_State(SOLVER_TURNING);
            } else {
                int8_t nx = (int8_t)curr_x + DIR_DX[curr_dir];
                int8_t ny = (int8_t)curr_y + DIR_DY[curr_dir];
                if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) {
                    BSP_BT_Printf("ERRO: Limite do mapa!\r\n");
                    solver_state = SOLVER_ERROR_STOP;
                    return;
                }
                turn_offset_dir  = 0;
                is_wall_aligning = false;
                Safe_MoveOneCell(explore_speed_mms);
                Enter_State(SOLVER_MOVING_CELL);
            }
            break;
        }

        case SOLVER_ALIGN_FRONT: {
            uint32_t timeout = is_wall_aligning ? ALIGN_TIMEOUT_MS : PRE_TURN_STEP_TIMEOUT_MS;
            bool timed_out   = Is_State_TimedOut(timeout);

            if (Motion_IsTargetReached() || Motion_GetMode() == MOTION_IDLE || timed_out) {
                if (timed_out) {
                    Safe_HoldPosition();
                }

                if (is_wall_aligning) {
                    uint8_t ax = DIR_AXIS[curr_dir];
                    axis_offset_mm[ax] = 0.0f;
                    axis_aligned[ax]   = true;
                }

                is_wall_aligning = false;
                Safe_TurnInPlace(pending_turn_deg);
                Enter_State(SOLVER_TURNING);
            }
            break;
        }

        case SOLVER_TURNING: {
            bool timed_out = Is_State_TimedOut(TURN_TIMEOUT_MS);
            if (Motion_IsTargetReached() || Motion_GetMode() == MOTION_IDLE || timed_out) {
                if (timed_out) {
                    Safe_HoldPosition();
                }
                curr_dir = next_dir;

                int8_t nx = (int8_t)curr_x + DIR_DX[curr_dir];
                int8_t ny = (int8_t)curr_y + DIR_DY[curr_dir];
                if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) {
                    BSP_BT_Printf("ERRO: Limite do mapa!\r\n");
                    solver_state = SOLVER_ERROR_STOP;
                    return;
                }

                Safe_MoveOneCell(explore_speed_mms);
                Enter_State(SOLVER_MOVING_CELL);
            }
            break;
        }

        case SOLVER_MOVING_CELL: {
            float traveled_mm = Odom_GetTotalDistanceMM() - move_start_dist_mm;

            /* Amostra as laterais da proxima celula entre 45 mm e 85 mm */
            if (!side_walls_latched && traveled_mm >= SAMPLE_START_MM && traveled_mm <= SAMPLE_END_MM) {
                sample_cnt++;
                sample_sum_r_mm += BSP_IR_GetDistanceMM(IR_RIGHT_45);
                sample_sum_l_mm += BSP_IR_GetDistanceMM(IR_LEFT_45);
            } else if (!side_walls_latched && traveled_mm > SAMPLE_END_MM) {
                Finalize_Side_Latch();
            }

            bool timed_out = Is_State_TimedOut(MOVE_TIMEOUT_MS);
            if (Motion_IsTargetReached() || Motion_GetMode() == MOTION_IDLE || timed_out) {
                if (timed_out) {
                    Safe_HoldPosition();
                }

                /* Se foi bloqueado antes da metade da celula, registra parede e nao avanca coordenada */
                if (traveled_mm < (CELL_STEP_MM * 0.5f)) {
                    Register_Wall(curr_x, curr_y, curr_dir);
                    solver_state = SOLVER_SENSE_AND_DECIDE;
                    return;
                }

                Finalize_Side_Latch();
                Register_OpenPassage(curr_x, curr_y, curr_dir);

                curr_x = (uint8_t)((int8_t)curr_x + DIR_DX[curr_dir]);
                curr_y = (uint8_t)((int8_t)curr_y + DIR_DY[curr_dir]);
                solver_state = SOLVER_SENSE_AND_DECIDE;
            }
            break;
        }

        default:
            break;
    }
}

void MazeSolver_PrintMapBT(void) {
    BSP_BT_Printf("\r\n--- MAPA 8x8 ---\r\n");
    for (int8_t y = MAZE_SIZE - 1; y >= 0; y--) {
        for (uint8_t x = 0; x < MAZE_SIZE; x++) {
            BSP_BT_Printf((maze_map[y][x] & WALL_NORTH) ? "+---" : "+   ");
        }
        BSP_BT_Printf("+\r\n");

        for (uint8_t x = 0; x < MAZE_SIZE; x++) {
            char center = ' ';
            if (x == MAZE_START_X && y == MAZE_START_Y) center = 'S';
            else if (x == goal_x && y == goal_y)       center = 'G';
            else if (maze_map[y][x] & CELL_VISITED)     center = '.';

            BSP_BT_Printf("%c %c ", (maze_map[y][x] & WALL_WEST) ? '|' : ' ', center);
        }
        BSP_BT_Printf("%c\r\n", (maze_map[y][MAZE_SIZE - 1] & WALL_EAST) ? '|' : ' ');
        HAL_Delay(15);
    }
    for (uint8_t x = 0; x < MAZE_SIZE; x++) {
        BSP_BT_Printf((maze_map[0][x] & WALL_SOUTH) ? "+---" : "+   ");
    }
    BSP_BT_Printf("+\r\n");
}

Solver_State_t MazeSolver_GetState(void)     { return solver_state; }
uint8_t        MazeSolver_GetCurrentX(void)  { return curr_x; }
uint8_t        MazeSolver_GetCurrentY(void)  { return curr_y; }
Maze_Dir_t     MazeSolver_GetCurrentDir(void){ return curr_dir; }
uint8_t        MazeSolver_GetCellWalls(uint8_t x, uint8_t y) {
    if (x >= MAZE_SIZE || y >= MAZE_SIZE) return 0x0FU;
    return maze_map[y][x];
}
