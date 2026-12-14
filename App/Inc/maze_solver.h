#ifndef MAZE_SOLVER_H
#define MAZE_SOLVER_H

#include <stdint.h>
#include <stdbool.h>

/* ==================== CONFIGURAÇÃO DA ARENA 8x8 ==================== */
#define MAZE_SIZE               8

/* Célula e direção inicial (0=Norte/+Y, 1=Leste/+X, 2=Sul/-Y, 3=Oeste/-X) */
#define MAZE_START_X            0
#define MAZE_START_Y            0
#define MAZE_START_DIR          DIR_NORTH

/* Célula de chegada */
#define MAZE_GOAL_X             7
#define MAZE_GOAL_Y             7

/* Velocidade de exploração célula a célula (mm/s) */
#define MAZE_EXPLORE_SPEED_MMS  220.0f

/* Máscaras de bits do mapa */
#define WALL_NORTH              0x01U
#define WALL_EAST               0x02U
#define WALL_SOUTH              0x04U
#define WALL_WEST               0x08U
#define CELL_VISITED            0x10U

typedef enum {
    DIR_NORTH = 0,
    DIR_EAST  = 1,
    DIR_SOUTH = 2,
    DIR_WEST  = 3
} Maze_Dir_t;

typedef enum {
    WALL_FOLLOW_RIGHT = 0,
    WALL_FOLLOW_LEFT  = 1
} Wall_Follow_Rule_t;

typedef enum {
    SOLVER_IDLE = 0,
    SOLVER_SENSE_AND_DECIDE,
    SOLVER_ALIGN_FRONT,
    SOLVER_TURNING,
    SOLVER_MOVING_CELL,
    SOLVER_GOAL_REACHED,
    SOLVER_ERROR_STOP
} Solver_State_t;

void           MazeSolver_Init(Wall_Follow_Rule_t rule);
void           MazeSolver_Start(uint8_t start_x, uint8_t start_y, Maze_Dir_t start_dir,
                                uint8_t goal_x, uint8_t goal_y);
void           MazeSolver_Stop(void);
void           MazeSolver_Tick(void);
void           MazeSolver_PrintMapBT(void);

Solver_State_t MazeSolver_GetState(void);
uint8_t        MazeSolver_GetCurrentX(void);
uint8_t        MazeSolver_GetCurrentY(void);
Maze_Dir_t     MazeSolver_GetCurrentDir(void);
uint8_t        MazeSolver_GetCellWalls(uint8_t x, uint8_t y);

#endif /* MAZE_SOLVER_H */
