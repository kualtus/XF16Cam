#include <stdio.h>
#include <string.h>
#include "xf16cam_ptz.h"
#include "xf16cam_config.h"

#include "kernel/os/os.h"
#include "driver/chip/hal_gpio.h"

#ifndef NO_PTZ

#define MOTOR_GPIO_PORT                GPIO_PORT_B

//Horizontal/pan motor
#define HORIZONTAL_MOTOR_BIT_3 GPIO_PIN_3
#define HORIZONTAL_MOTOR_BIT_2 GPIO_PIN_5
#define HORIZONTAL_MOTOR_BIT_1 GPIO_PIN_2
#define HORIZONTAL_MOTOR_BIT_0 GPIO_PIN_6

#define HORIZONTAL_STEPS 50
#define HORIZONTAL_HOME_STEPS 4096


//Vertical/tilt motor
#define VERTICAL_MOTOR_BIT_3   GPIO_PIN_14
#define VERTICAL_MOTOR_BIT_2   GPIO_PIN_15
#define VERTICAL_MOTOR_BIT_1   GPIO_PIN_4
#define VERTICAL_MOTOR_BIT_0   GPIO_PIN_7

#define VERTICAL_STEPS 35
#define VERTICAL_HOME_STEPS 1350
#define PTZ_STEP_DELAY_MS 2

static _Atomic int g_ptz_ready;
static OS_Thread_t g_motor_thread;
enum { MOTOR_OFFLINE, MOTOR_IDLE, LEFT_CMD, RIGHT_CMD, UP_CMD, DOWN_CMD, HOME_CMD };
static _Atomic int g_command;

static const GPIO_Pin g_horizontal_motor_pins[4] = {
	HORIZONTAL_MOTOR_BIT_3, HORIZONTAL_MOTOR_BIT_2,
	HORIZONTAL_MOTOR_BIT_1, HORIZONTAL_MOTOR_BIT_0,
};
static const GPIO_Pin g_vertical_motor_pins[4] = {
	VERTICAL_MOTOR_BIT_3, VERTICAL_MOTOR_BIT_2,
	VERTICAL_MOTOR_BIT_1, VERTICAL_MOTOR_BIT_0,
};
static const uint8_t g_ptz_halfstep[8] = {
	0x09, 0x08, 0x0C, 0x04, 0x06, 0x02, 0x03, 0x01,
};
static unsigned int g_horizontal_step;
static unsigned int g_vertical_step;

__xip_text
static void __attribute__((noinline)) xf16cam_ptz_init(void)
{
	unsigned int pin_index;

		GPIO_InitParam output = {
		.mode = GPIOx_Pn_F1_OUTPUT,
		.driving = GPIO_DRIVING_LEVEL_1,
		.pull = GPIO_PULL_NONE,
	};

	for (pin_index = 0; pin_index < 4; ++pin_index) {
		HAL_GPIO_Init(MOTOR_GPIO_PORT, g_horizontal_motor_pins[pin_index], &output);
		HAL_GPIO_Init(MOTOR_GPIO_PORT, g_vertical_motor_pins[pin_index], &output);
		HAL_GPIO_WritePin(MOTOR_GPIO_PORT, g_horizontal_motor_pins[pin_index], GPIO_PIN_LOW);
		HAL_GPIO_WritePin(MOTOR_GPIO_PORT, g_vertical_motor_pins[pin_index], GPIO_PIN_LOW);
	}
	g_horizontal_step = 0;
	g_vertical_step = 0;
	g_ptz_ready = 1;
    printf("xf16cam PTZ: initialized\n");
}

//The stepper motors need to be powered down when the camera is going to sleep,
//otherwise they will draw current, will be hot and drain the battery.
__xip_text
static void xf16cam_ptz_power_down(void)
{
	unsigned int pin_index;

	for (pin_index = 0; pin_index < 4; ++pin_index) {
		HAL_GPIO_WritePin(MOTOR_GPIO_PORT, g_horizontal_motor_pins[pin_index], GPIO_PIN_LOW);
		HAL_GPIO_WritePin(MOTOR_GPIO_PORT, g_vertical_motor_pins[pin_index], GPIO_PIN_LOW);
        HAL_GPIO_DeInit(MOTOR_GPIO_PORT, g_horizontal_motor_pins[pin_index]);
        HAL_GPIO_DeInit(MOTOR_GPIO_PORT, g_vertical_motor_pins[pin_index]);
	}
	g_ptz_ready = 0;
    printf("xf16cam PTZ: powered down\n");
}

__xip_text
static void ptz_write_phase(const GPIO_Pin *pins, unsigned int phase)
{
	unsigned int bit;

	for (bit = 0; bit < 4; ++bit)
		HAL_GPIO_WritePin(MOTOR_GPIO_PORT, pins[bit],
		                  (g_ptz_halfstep[phase] & (1U << (3U - bit))) ?
		                  GPIO_PIN_HIGH : GPIO_PIN_LOW);
}

__xip_text
static void ptz_move(const GPIO_Pin *pins, unsigned int *step,
			    unsigned int steps, int direction)
{
	if (xf16cam_update_active())
		return;
    if (!g_ptz_ready) {
        xf16cam_ptz_init();
    }
	printf("xf16cam PTZ: moving %u steps %s\n", steps, direction > 0 ? "forward" : "backward");
	unsigned int step_count;
	for (step_count = 0; step_count < steps; ++step_count) {
		if (xf16cam_update_active())
			return;
		if (direction > 0)
			*step = (*step + 1U) % 8U;
		else
			*step = (*step + 7U) % 8U;
		ptz_write_phase(pins, *step);
		OS_MSleep(PTZ_STEP_DELAY_MS);
	}
	printf("xf16cam PTZ: move complete\n");
}

__xip_text
static void ptz_move_left(void)
{
	ptz_move(g_horizontal_motor_pins, &g_horizontal_step, HORIZONTAL_STEPS, -1);
}

__xip_text
static void ptz_move_right(void)
{
	ptz_move(g_horizontal_motor_pins, &g_horizontal_step, HORIZONTAL_STEPS, 1);
}

__xip_text
static void ptz_move_up(void)
{
	ptz_move(g_vertical_motor_pins, &g_vertical_step, VERTICAL_STEPS, 1);
}

__xip_text
static void ptz_move_down(void)
{
	ptz_move(g_vertical_motor_pins, &g_vertical_step, VERTICAL_STEPS, -1);
}

__xip_text
static void ptz_move_home(void)
{
	if (!g_ptz_ready) {
		xf16cam_ptz_init();
	}
	printf("xf16cam PTZ: homing to mechanical stops\n");
	ptz_move(g_horizontal_motor_pins, &g_horizontal_step,
	         HORIZONTAL_HOME_STEPS, -1);
	ptz_move(g_vertical_motor_pins, &g_vertical_step,
	         VERTICAL_HOME_STEPS, -1);

	/* Release both end stops by one normal movement increment. */
	ptz_move(g_horizontal_motor_pins, &g_horizontal_step,
	         HORIZONTAL_STEPS, 1);
	ptz_move(g_vertical_motor_pins, &g_vertical_step,
	         VERTICAL_STEPS, 1);
	g_horizontal_step = 0;
	g_vertical_step = 0;
	printf("xf16cam PTZ: homing complete\n");
}

/* Only this task touches motor pins. Keep the command occupied for
 * the entire move and start the idle timeout after the last step. */
__xip_text
static void motor_task(void *arg)
{
	uint32_t last;
	(void)arg;
	xf16cam_ptz_init();
	last = OS_TicksToMSecs(OS_GetTicks());
	g_command = MOTOR_IDLE;
	for (;;) {
		int command = g_command;
		if (command == MOTOR_IDLE) {
			if (g_ptz_ready && (xf16cam_update_active() ||
			    OS_TicksToMSecs(OS_GetTicks()) - last >= PTZ_IDLE_TIMEOUT_MS))
				xf16cam_ptz_power_down();
			OS_MSleep(20);
			continue;
		}
		switch (command) {
		case LEFT_CMD: ptz_move_left(); break;
		case RIGHT_CMD: ptz_move_right(); break;
		case UP_CMD: ptz_move_up(); break;
		case DOWN_CMD: ptz_move_down(); break;
		case HOME_CMD: ptz_move_home(); break;
		}
		if (xf16cam_update_active() && g_ptz_ready)
			xf16cam_ptz_power_down();
		last = OS_TicksToMSecs(OS_GetTicks());
		g_command = MOTOR_IDLE;
	}
}

__xip_text
int xf16cam_ptz_start(void)
{
	return OS_ThreadCreate(&g_motor_thread, "xf16cam-ptz", motor_task, NULL,
	                       OS_THREAD_PRIO_APP, 2048) == OS_OK ? 0 : -1;
}

__xip_text
int xf16cam_ptz_submit(const char *direction)
{
	int command = !strcmp(direction, "left") ? LEFT_CMD :
	              !strcmp(direction, "right") ? RIGHT_CMD :
	              !strcmp(direction, "up") ? UP_CMD :
	              !strcmp(direction, "down") ? DOWN_CMD :
	              !strcmp(direction, "home") ? HOME_CMD : MOTOR_OFFLINE;
	int expected = MOTOR_IDLE;
	return command != MOTOR_OFFLINE && !xf16cam_update_active() &&
	       __atomic_compare_exchange_n(&g_command, &expected, command, 0,
	                                   __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST) ? 0 : -1;
}

int xf16cam_ptz_idle(void)
{
	return g_command <= MOTOR_IDLE && !g_ptz_ready;
}

#endif