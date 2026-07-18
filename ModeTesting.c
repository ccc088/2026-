/*
 * ModuleTesting - 循迹小车主控制程序
 * 架构: SysTick 100Hz 标志位驱动
 *
 * 按键:
 *   Key1: 停车
 *   Key2: 启动循迹
 *
 * OLED: 左=外环PD 右=实际速度
 */

#include "ModeTesting.h"
#include "Drive/Control/PID.h"
#include "Drive/Control/motor.h"
#include "Drive/Encoder/encoder.h"
#include "Drive/Tracking/Track.h"
#include "Drive/Serial/serial.h"
#include "Drive/WIT/wit.h"
#include <stdio.h>
#include <string.h>

static uint8_t  running    = 0;//全车运行标志位
static uint8_t  turn_state = 0;//状态机标志位
static uint8_t  skip_control_once = 0;//启动后跳过一拍内环
static int8_t   turn_dir   = 0;//直角弯方向
static float    base_speed = -5.0f;//基础速度
static CascadePID_t pid;//串级PID控制结构体
static float    enc_lf = 0.0f, enc_rf = 0.0f;//编码器软件滤波值
unsigned char Key_Val, Key_Old, Key_Down, Key_Up;//三行按键代码

#define TURN_DELTA_RATIO 0.8f

int fputc(int c, FILE *stream)//串口重定向
{
    DL_UART_Main_transmitDataBlocking(UART_EXTEND_INST, c);
    return c;
}

static void Key_Scan(void)//按键代码
{
    static uint8_t debounce = 0;
    if (++debounce < 2) return;
    debounce = 0;
    Key_Val  = Key_Read();
    Key_Down = Key_Val & (Key_Old ^ Key_Val);
    Key_Up   = ~Key_Val & (Key_Old ^ Key_Val);
    Key_Old  = Key_Val;
}

static void display_update(void)//oled屏幕显示内容
{
    char buf[8];
    encoder_speed_t enc;//编码器速度结构体
    hal_encoder_get_speed_cached(&enc);

    /* 左半屏: 外环PD */
    char mode[8]; sprintf(mode, "%s%c", running ? "RUN" : "STOP", "012"[turn_state]);
    OLED_ShowString(0, 0, (uint8_t*)mode, 16);
    OLED_ShowString(0, 2, (uint8_t*)"P:", 16);
    sprintf(buf, "%.1f", pid.line_kp);
    OLED_ShowString(16, 2, (uint8_t*)buf, 16);
    OLED_ShowString(0, 4, (uint8_t*)"D:", 16);
    sprintf(buf, "%.1f", pid.line_kd);
    OLED_ShowString(16, 4, (uint8_t*)buf, 16);
    OLED_ShowString(0, 6, (uint8_t*)"L:", 16);
    sprintf(buf, "%.0f", pid.line_limit);
    OLED_ShowString(16, 6, (uint8_t*)buf, 16);

    /* 右半屏: 实际速度 */
    OLED_ShowString(64, 2, (uint8_t*)"L:", 16);
    sprintf(buf, "%4d", enc.left);
    OLED_ShowString(80, 2, (uint8_t*)buf, 16);
    OLED_ShowString(64, 4, (uint8_t*)"R:", 16);
    sprintf(buf, "%4d", enc.right);
    OLED_ShowString(80, 4, (uint8_t*)buf, 16);
}

static void control_reset_runtime(void)
{
    turn_state = 0;
    turn_dir = 0;
    enc_lf = 0.0f;
    enc_rf = 0.0f;
    hal_encoder_reset();
    PID_Reset(&pid);
}

static float get_turn_delta(void)
{
    float speed_abs = (base_speed < 0.0f) ? -base_speed : base_speed;
    return speed_abs * TURN_DELTA_RATIO;
}

int main(void)
{
    SYSCFG_DL_init();
    SysTick_Init();
    printf("\r\n=== Ready ===\r\n");
    Motor_Init();//电机初始化
    hal_encoder_init();//编码器初始化

    OLED_Init();//oled屏幕初始化
    OLED_Clear();//oled屏幕刷新
     MPU6050_Init();  // 暂时注释排查串口问题
    // WIT_Init();//维特陀螺仪初始化

    PID_Init(&pid);//初始化PID控制器
    PID_SetMode(&pid, NAV_MODE_LINE);
    PID_SetLine_P(&pid, 0.1f, 1.0f, 10.0f);//内
    PID_SetSpeed_PID(&pid, 30.0f, 2.0f, 20.0f, 300.0f);



    while (1) {
        if (flag_10ms) {
            flag_10ms = 0;

            Key_Scan();
            if (Key_Down == 0x01) {
                running = 0;
                control_reset_runtime();
            }
            if (Key_Down == 0x02) {
                control_reset_runtime();
                skip_control_once = 1;
                running = 1;
            }

            // Read_Quad();

            if (running && skip_control_once) {
                skip_control_once = 0;
            } else if (running) {
                 int16_t line_pos = track_get_position();
                uint8_t raw = track_get_raw();

                /* ---- 直角/锐角状态机 ---- */
                
                switch (turn_state) {
                case 0: /* 正常循迹 */
                    OuterLoop_Update_Line(&pid, -(float)line_pos);
                    /* 最外侧检测到线 → 标记方向 */
                    if (raw & 0x01)      { turn_dir = 1; turn_state = 1; }  /* 最左 → 左转 */
                    else if (raw & 0x20) { turn_dir = -1; turn_state = 1; }  /* 最右 → 右转 */
                    break;

                case 1: /* 已标记, 等丢线 */
                    OuterLoop_Update_Line(&pid, -(float)line_pos);
                    if (track_is_lost()) {
                        turn_state = 2;                          /* 丢线 → 转弯 */
                    } else if (!(raw & (turn_dir == 1 ? 0x01 : 0x20))) {
                        turn_state = 0;                          /* 外传感器复位 → 取消 */
                    }
                    break;

                case 2: /* 强制转弯 */
                    pid.delta_speed = turn_dir * get_turn_delta();
                    if (raw != 0x00) { turn_state = 0; turn_dir = 0; pid.filter_output = 0; }  /* 扫回线 → 退出并清滤波 */
                    break;
                }

                encoder_speed_t enc;
                hal_encoder_get_speed(&enc);//获取左右轮脉冲增量

                enc_lf = 0.3f * enc.left  + 0.7f * enc_lf;//平滑毛刺
                enc_rf = 0.3f * enc.right + 0.7f * enc_rf;//平滑毛刺

                InnerLoop_Update(&pid, base_speed, enc_lf, enc_rf);//设置左右轮pwm

                static uint8_t uart_cnt = 0;
                if (++uart_cnt >= 3) {
                    uart_cnt = 0;
                    serial_printf("%d,%d,%d,%d,%d,%.0f,0x%02X,%d\n",
                    -(int)enc_lf, -(int)enc_rf,
                    -(int)pid.left_target, -(int)pid.right_target,
                    (int)line_pos, pid.delta_speed,
                    raw, turn_state);
                }
            }

            {
                static uint8_t oled_cnt = 0;
                if (!running && ++oled_cnt >= 10) {
                    oled_cnt = 0;
                    display_update();
                }
            }
         }
    }
}
