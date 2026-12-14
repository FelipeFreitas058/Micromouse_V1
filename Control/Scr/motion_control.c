#include "motion_control.h"
#include "pid.h"
#include "odometry.h"
#include "motion_profile.h"
#include "bsp_motor.h"
#include "bsp_encoder.h"
#include "bsp_ir_sensor.h"
#include <math.h>

/* Instâncias dos 3 controladores PID */
static PID_Controller_t pid_linear; /* Controla posição/velocidade linear */
static PID_Controller_t pid_angular; /* Controla ângulo/velocidade angular */
static PID_Controller_t pid_wall; /* Calcula correção angular pelas paredes IR */ //-----------------

/* Ganhos de Feedforward (antecipam o PWM proporcional à velocidade desejada) */
static float kff_linear = 1.20f; /* PWM por (mm/s) — calibrar na bancada */
static float kff_angular = 0.9f; /* PWM por (graus/s) — calibrar na bancada */

/* Perfis trapezoidais ativos */
static Motion_Profile_t linear_profile;
static Motion_Profile_t angular_profile;

/* Estado da máquina de controle */
static volatile Motion_Mode_t current_mode = MOTION_IDLE;
static volatile bool target_reached = true;
static uint16_t align_stable_cnt = 0;

static float Clamp(float val, float min_val, float max_val) {
	if (val > max_val)
		return max_val;
	if (val < min_val)
		return min_val;
	return val;
}

/* Calcula o ajuste de ângulo (em graus) usando os sensores IR laterais a 45° */
static float Compute_SideWall_AngleOffset(float dt_sec) {
	bool has_left = BSP_IR_HasWall(IR_LEFT_45);
	bool has_right = BSP_IR_HasWall(IR_RIGHT_45);

	/* Não corrige lateralmente se estiver muito perto de uma parede frontal (evita distorção) */
	if (BSP_IR_GetDistanceMM(IR_FRONT_LEFT) < 65.0f
			|| BSP_IR_GetDistanceMM(IR_FRONT_RIGHT) < 65.0f) {
		PID_Reset(&pid_wall);
		return 0.0f;
	}

	float wall_error = 0.0f;

	if (has_left && has_right) {
		/* Paredes dos dois lados: busca centralizar (dist_esq == dist_dir) */
		wall_error = BSP_IR_GetDistanceMM(IR_LEFT_45)
				- BSP_IR_GetDistanceMM(IR_RIGHT_45);
	} else if (has_left) {
		/* Apenas parede esquerda: mantém distância de referência */
		wall_error = BSP_IR_GetDistanceMM(IR_LEFT_45) - IR_IDEAL_SIDE_WALL_MM;
	} else if (has_right) {
		/* Apenas parede direita: mantém distância de referência */
		wall_error = IR_IDEAL_SIDE_WALL_MM - BSP_IR_GetDistanceMM(IR_RIGHT_45);
	} else {
		/* Cruzamento aberto (sem paredes): confia apenas nos encoders */
		PID_Reset(&pid_wall);
		return 0.0f;
	}

	/* Retorna um offset angular limitado em graus */
	return PID_Compute(&pid_wall, 0.0f, -wall_error, dt_sec);
}

void Motion_Init(void) {
	/* Valores iniciais conservadores para N20 20.5:1 com roda de 22 mm */
	PID_Init(&pid_linear, 20.0f, 0.0f, 0.5f, -900.0f, 900.0f);
	PID_Init(&pid_angular, 20.0f, 1.0f, 0.2f, -700.0f, 700.0f);
	PID_Init(&pid_wall, 0.22f, 0.0f, 0.02f, -IR_WALL_MAX_CORRECTION_DEG,
	IR_WALL_MAX_CORRECTION_DEG);

	Profile_Reset(&linear_profile, Odom_GetTotalDistanceMM());
	Profile_Reset(&angular_profile, Odom_GetTotalAngleDeg());

	current_mode = MOTION_IDLE;
	target_reached = true;
}

void Motion_StopAndCoast(void) {
	current_mode = MOTION_IDLE;
	target_reached = true;
	BSP_Motor_Coast(MOTOR_LEFT);
	BSP_Motor_Coast(MOTOR_RIGHT);
}

void Motion_HoldPosition(void) {   //-----------------
	float curr_dist = Odom_GetTotalDistanceMM();
	float curr_ang = Odom_GetTotalAngleDeg();

	Profile_Reset(&linear_profile, curr_dist);
	Profile_Reset(&angular_profile, curr_ang);

	PID_Reset(&pid_linear);
	PID_Reset(&pid_angular);
	PID_Reset(&pid_wall);

	current_mode = MOTION_HOLD;
	target_reached = true;
}

void Motion_MoveStraight(float distance_mm, float v_cruise_mms, float v_end_mms) {
	float curr_dist = Odom_GetTotalDistanceMM();
	float curr_ang = Odom_GetTotalAngleDeg();
	float curr_vel = 0.5f
			* (BSP_Encoder_GetVelocityMMS(MOTOR_LEFT)
					+ BSP_Encoder_GetVelocityMMS(MOTOR_RIGHT));

	PID_Reset(&pid_linear);
	PID_Reset(&pid_angular);
	PID_Reset(&pid_wall);

	Profile_Start(&linear_profile, curr_dist, distance_mm, curr_vel,
			v_cruise_mms, v_end_mms,
			DEFAULT_LINEAR_ACCEL_MMS2,
			DEFAULT_LINEAR_DECEL_MMS2);

	/* Mantém o ângulo atual como referência da reta */
	Profile_Reset(&angular_profile, curr_ang); //-----------------

	target_reached = false;
	current_mode = MOTION_STRAIGHT;
}

void Motion_MoveCells(int8_t num_cells, float v_cruise_mms, bool stop_at_end) {
	Motion_MoveStraight((float) num_cells * 180.0f, v_cruise_mms,
			stop_at_end ? 0.0f : v_cruise_mms);
}

void Motion_TurnInPlace(float angle_deg, float omega_cruise_degs) {
	float curr_dist = Odom_GetTotalDistanceMM();
	float curr_ang = Odom_GetTotalAngleDeg();

	PID_Reset(&pid_linear);
	PID_Reset(&pid_angular);
	PID_Reset(&pid_wall);

	/* Trava a posição linear no centro de giro */
	Profile_Reset(&linear_profile, curr_dist);

	/* Inicia perfil trapezoidal angular */
	Profile_Start(&angular_profile, curr_ang, angle_deg, 0.0f,
			omega_cruise_degs, 0.0f,
			DEFAULT_ANGULAR_ACCEL_DEGS2,
			DEFAULT_ANGULAR_DECEL_DEGS2);

	target_reached = false;
	current_mode = MOTION_TURN;
}

void Motion_AlignFrontWall(void) {
	/* Só inicia se realmente houver parede na frente */
	if (!BSP_IR_HasWall(IR_FRONT_LEFT) || !BSP_IR_HasWall(IR_FRONT_RIGHT)) {
		target_reached = true;
		return;
	}

	PID_Reset(&pid_linear);
	PID_Reset(&pid_angular);
	align_stable_cnt = 0;
	target_reached = false;
	current_mode = MOTION_ALIGN_FRONT;
}

void Motion_Update1kHz(float dt_sec) {
	if (current_mode == MOTION_IDLE || dt_sec <= 0.0f) {
		return;
	}

	float curr_dist = Odom_GetTotalDistanceMM();
	float curr_ang = Odom_GetTotalAngleDeg();

	float lin_pwm = 0.0f;
	float ang_pwm = 0.0f;

	switch (current_mode) {
	case MOTION_HOLD: {
		float ang_error = angular_profile.setpoint_pos - curr_ang;

		/* Evita windup se você segurar o robô torcido com a mão (> 5 graus);
		 abaixo de 5 graus, o Ki atua para zerar o atrito estático final */
		if (fabsf(ang_error) > 5.0f) {
			PID_Reset(&pid_angular);
		}

		lin_pwm = PID_Compute(&pid_linear, linear_profile.setpoint_pos,
				curr_dist, dt_sec);
		ang_pwm = PID_Compute(&pid_angular, angular_profile.setpoint_pos,
				curr_ang, dt_sec);
		break;
	}

	case MOTION_STRAIGHT: {

		static uint16_t stall_cnt = 0;
		float avg_wheel_vel = 0.5f
				* (fabsf(BSP_Encoder_GetVelocityMMS(MOTOR_LEFT))
						+ fabsf(BSP_Encoder_GetVelocityMMS(MOTOR_RIGHT)));

		if (fabsf(linear_profile.setpoint_vel) > 80.0f
				&& avg_wheel_vel < 15.0f) {
			stall_cnt++;
			if (stall_cnt >= 150) {
				stall_cnt = 0;
				Motion_StopAndCoast();
				break;
			}
		} else {
			stall_cnt = 0;
		}

		/* 1. Atualiza perfil linear */
		Profile_Update(&linear_profile, curr_dist, dt_sec);

		/* 2. Proteção contra colisão frontal: se há parede à frente e atingiu o centro da célula */
		if (linear_profile.direction > 0.0f && BSP_IR_HasWall(IR_FRONT_LEFT)
				&& BSP_IR_HasWall(IR_FRONT_RIGHT)) {
			float avg_front = 0.5f
					* (BSP_IR_GetDistanceMM(IR_FRONT_LEFT)
							+ BSP_IR_GetDistanceMM(IR_FRONT_RIGHT));
			if (avg_front <= IR_FRONT_STOP_DIST_MM) {
				linear_profile.target_pos = curr_dist;
				linear_profile.setpoint_pos = curr_dist;
				linear_profile.setpoint_vel = 0.0f;
				linear_profile.is_finished = true;
			}
		}

		/* 3. Calcula correção angular pelos sensores laterais a 45° */
		float wall_angle_offset = 0.0f;
		if (linear_profile.direction > 0.0f
				&& fabsf(linear_profile.setpoint_vel) > 50.0f) {
			wall_angle_offset = Compute_SideWall_AngleOffset(dt_sec);
		}

		lin_pwm = PID_Compute(&pid_linear, linear_profile.setpoint_pos,
				curr_dist, dt_sec) + (kff_linear * linear_profile.setpoint_vel);

		float target_heading = angular_profile.setpoint_pos + wall_angle_offset;
		ang_pwm = PID_Compute(&pid_angular, target_heading, curr_ang, dt_sec);

		/* 5. Verifica conclusão do trecho */
		if (linear_profile.is_finished
				&& fabsf(linear_profile.target_pos - curr_dist) < 3.0f) { //----------------- por que verificar < 3.0f
			target_reached = true;
			if (linear_profile.v_end == 0.0f) {
				current_mode = MOTION_HOLD;
			} //----------------- e se não tiver nada, o modo fica em MOTION_STRAIGHT mesmo?
		}
		break;
	}

	case MOTION_TURN: {
		/* 1. Atualiza perfil angular */
		Profile_Update(&angular_profile, curr_ang, dt_sec);

		/* 2. Mantém o centro do robô parado enquanto gira */
		lin_pwm = PID_Compute(&pid_linear, linear_profile.setpoint_pos,
				curr_dist, dt_sec);

		/* 3. Só ativa o integrador no final do giro (últimos 5° e rampa quase parada)
		 para vencer o atrito estático sem acumular erro durante o movimento */
		float ang_error = angular_profile.setpoint_pos - curr_ang;
		if (fabsf(ang_error) > 5.0f
				|| fabsf(angular_profile.setpoint_vel) > 15.0f) {
			PID_Reset(&pid_angular);
		}

		/* 4. Controla o giro + Feedforward angular */
		ang_pwm = PID_Compute(&pid_angular, angular_profile.setpoint_pos,
				curr_ang, dt_sec)
				+ (kff_angular * angular_profile.setpoint_vel);

		/* 5. Verifica conclusão da rotação e limpa o integrador ao travar em HOLD */
		if (angular_profile.is_finished
				&& fabsf(angular_profile.target_pos - curr_ang) < 1.0f) {
			PID_Reset(&pid_angular);
			target_reached = true;
			current_mode = MOTION_HOLD;
		}
		break;
	}

	case MOTION_ALIGN_FRONT: {
		static uint16_t align_timeout_cnt = 0;

		float d_fl = BSP_IR_GetDistanceMM(IR_FRONT_LEFT);
		float d_fr = BSP_IR_GetDistanceMM(IR_FRONT_RIGHT);

		/* 1. Segurança: se algum sensor perder a parede frontal (> 110 mm), aborta */
		if (d_fl > 110.0f || d_fr > 110.0f) {
			align_stable_cnt = 0;
			align_timeout_cnt = 0;
			Motion_HoldPosition();
			break;
		}

		const float FRONT_SENSOR_BIAS_MM = 0.0f;

		float avg_dist = 0.5f * (d_fl + d_fr);
		float dist_error = avg_dist - IR_FRONT_STOP_DIST_MM;
		float angle_error = (d_fr - d_fl) - FRONT_SENSOR_BIAS_MM;

		/* Velocidade linear atual para amortecer a chegada e evitar o efeito "vai e volta" */
		float avg_vel = 0.5f
				* (BSP_Encoder_GetVelocityMMS(MOTOR_LEFT)
						+ BSP_Encoder_GetVelocityMMS(MOTOR_RIGHT));

		/* 2. Se ainda estiver longe e torto (> 5 mm de diferença), endireita o ângulo antes de avançar */
		if (fabsf(angle_error) > 5.0f && dist_error > 0.0f) {
			lin_pwm = 0.0f;
		} else {
			lin_pwm = Clamp((dist_error * 14.0f) - (avg_vel * 1.8f), -500.0f,
					500.0f);
		}
		ang_pwm = Clamp(angle_error * 24.0f, -600.0f, 600.0f);

		align_timeout_cnt++;

		/* 3. Confirma estabilidade por 40 ms seguidos (ou encerra por timeout de 700 ms) */
		if ((fabsf(dist_error) < 1.5f && fabsf(angle_error) < 1.5f)
				|| align_timeout_cnt >= 700) {
			align_stable_cnt++;
			if (align_stable_cnt >= 40 || align_timeout_cnt >= 700) {
				align_stable_cnt = 0;
				align_timeout_cnt = 0;

				/* Zera erro acumulado de ângulo arredondando para o múltiplo de 90° mais próximo */
				float heading_deg = Odom_GetHeadingDeg();
				float snapped_deg = roundf(heading_deg / 90.0f) * 90.0f;
				Odom_SetHeadingRad(DEG_TO_RAD(snapped_deg));

				Motion_HoldPosition();
			}
		} else {
			align_stable_cnt = 0;
		}
		break;
	}

	default:
		break;
	}

	/* Mistura cinemática diferencial: Esq = Linear - Angular | Dir = Linear + Angular */
	int16_t left_cmd = (int16_t) Clamp(lin_pwm - ang_pwm, -MOTOR_MAX_SPEED,
	MOTOR_MAX_SPEED);
	int16_t right_cmd = (int16_t) Clamp(lin_pwm + ang_pwm, -MOTOR_MAX_SPEED,
	MOTOR_MAX_SPEED);

	BSP_Motor_SetSpeed(MOTOR_LEFT, left_cmd);
	BSP_Motor_SetSpeed(MOTOR_RIGHT, right_cmd);
}

bool Motion_IsTargetReached(void) {
	return target_reached;
}

Motion_Mode_t Motion_GetMode(void) {
	return current_mode;
}

void Motion_SetLinearTunings(float kp, float ki, float kd, float kff) {
	PID_SetTunings(&pid_linear, kp, ki, kd);
	kff_linear = kff;
}

void Motion_SetAngularTunings(float kp, float ki, float kd, float kff) {
	PID_SetTunings(&pid_angular, kp, ki, kd);
	kff_angular = kff;
}

void Motion_SetWallTunings(float kp, float ki, float kd) {
	PID_SetTunings(&pid_wall, kp, ki, kd);
}
