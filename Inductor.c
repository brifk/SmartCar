#include "include.h"

int pwm_l, pwm_r;
short dir_temp = 56;
int MotorDuty1 = 0;
int MotorDuty2 = 0;
int count = 0;
int speed_error;
int L_rpm, R_rpm, current_speed, target_speed = 90;
int speed = 0;
int sudu_l = 30; // hongdingyi
int sudu_r = 90;
float angle = 0;
float L_Angle = 170, R_Angle = 170;
int dis_count = 0;
int distanse = 0;

int16 Inductor[4];
int16 value[4][4] = {0};
int16 left_V;
int16 left_P;
int16 right_V;
int16 right_P;
int16 sum_V;
int16 sum_P;

float Error_V;
float Error_P;
float dir_Ki = 0.4;
float gy_Error = 0;
float last_gy_Error = 0;
float Giint = 0;
float dir_KP = 1.5;
float last_error = 0;
float PWM;

uint8_t key_flag = 1; // ��?���?�??
unsigned char dis_buff[2];
uint16 dis, last_dis = 0;

short Direction_PWM = 0; // ?�����
short big = 130, xiao = -10;
short benhuan_big = 100, benhuan_xiao = 80;
short left_benhuan_angle = 40, right_benhuan_angle = 35;
short e_count = 0;
short bizhang_step = 0;
short bizhang_step_count = 0;
short benhuan_turn_count = 1;
short speed_control_count = 0;
short L_benhuan_count = 0;
short R_benhuan_count = 0;
short show_count = 0;
short show_num = 0;
int bizhang_count = 0;
int ECPULSE1 = 0;
int ECPULSE2 = 0;
int sum_ECPULSE1 = 0;
int sum_ECPULSE2 = 0;

int L_flag = 0, R_flag = 0; // ����?
int runmod = 0;             // ����??
short Go = 0;               // ���?�?��
pid_param_t pid2, pid_l, pid_r;

void PID2_Init()
{
    PidInit(&pid2);
    pid2.kp = 16;   // 140
    pid2.ki = 0.41; // 1.2
    pid2.kd = 0;    // 1.3
}

void PID_L_Init()
{
    PidInit(&pid_l);
    pid_l.kp = 20;
    pid_l.ki = 0.6;
    pid_l.kd = 0;
}

void PID_R_Init()
{
    PidInit(&pid_r);
    pid_r.kp = 20;
    pid_r.ki = 0.6;
    pid_r.kd = 0;
}

void Inductor_Car(void)
{
    Pin_Init(); // ??���?�?��
    while (1)
    {
        if (show_num == 0)
        {
            OLED_show();
            if (!KEY_Read(KEY0)) // K0������?
            {
                switch (key_flag)
                {
                // case 1:
                //     pid2.kp += 1;
                //     break;
                case 1:
                    dir_temp += 1;
                    break;
                // case 2:
                //     pid2.ki += 0.01;
                //     break;
                case 2:
                    dir_KP += 0.1;
                    break;
                // case 3:
                //     pid2.kd += 0.01;
                //     break;
                case 3:
                    dir_Ki += 0.1;
                    break;
                case 4:
                    target_speed += 1;
                    break;
                case 5:
                    big += 1;
                    break;
                case 6:
                    xiao += 1;
                    break;
                case 7:
                    L_Angle += 10;
                    break;
                case 8:
                    R_Angle += 10;
                    break;
                case 9:
                    show_num += 1;
                    OLED_CLS();
                    break;
                }
                delayms(100);
            }
            if (!KEY_Read(KEY1)) // K1������?
            {
                switch (key_flag)
                {
                // case 1:
                //     pid2.kp -= 1;
                //     break;
                case 1:
                    dir_temp -= 1;
                    break;
                // case 2:
                //     pid2.ki -= 0.01;
                //     break;
                case 2:
                    dir_KP -= 0.1;
                    break;
                // case 3:
                //     pid2.kd -= 0.01;
                //     break;
                case 3:
                    dir_Ki -= 0.1;
                    break;
                case 4:
                    target_speed -= 1;
                    break;
                case 5:
                    big -= 1;
                    break;
                case 6:
                    xiao -= 1;
                    break;
                case 7:
                    L_Angle -= 10;
                    break;
                case 8:
                    R_Angle -= 10;
                    break;
                case 9:
                    show_num -= 1;
                    break;
                }
                delayms(100);
            }
            if (!KEY_Read(KEY2)) // K2������?
            {
                switch (key_flag)
                {
                case 1:
                    key_flag = 2;
                    break;
                case 2:
                    key_flag = 3;
                    break;
                case 3:
                    key_flag = 4;
                    break;
                case 4:
                    key_flag = 5;
                    break;
                case 5:
                    key_flag = 6;
                    break;
                case 6:
                    key_flag = 7;
                    break;
                case 7:
                    key_flag = 8;
                    break;
                case 8:
                    key_flag = 9;
                    break;
                case 9:
                    key_flag = 1;
                    break;
                }
                delayms(100);
            }
        }
        else if (show_num == 1)
        {
            OLED_show_1();
            if (!KEY_Read(KEY0)) // K0������?
            {
                switch (key_flag)
                {
                case 1:
                    benhuan_big += 1;
                    break;
                case 2:
                    benhuan_xiao += 1;
                    break;
                case 3:
                    left_benhuan_angle += 1;
                    break;
                case 4:
                    right_benhuan_angle += 1;
                    break;
                case 5:
                    show_num += 1;
                    break;
                }
                delayms(100);
            }
            if (!KEY_Read(KEY1)) // K1������?
            {
                switch (key_flag)
                {
                case 1:
                    benhuan_big -= 1;
                    break;
                case 2:
                    benhuan_xiao -= 1;
                    break;
                case 3:
                    left_benhuan_angle -= 1;
                    break;
                case 4:
                    right_benhuan_angle -= 1;
                    break;
                case 5:
                    show_num -= 1;
                    OLED_CLS();
                    break;
                }
                delayms(100);
            }
            if (!KEY_Read(KEY2)) // K2������?
            {
                switch (key_flag)
                {
                case 1:
                    key_flag = 2;
                    break;
                case 2:
                    key_flag = 3;
                    break;
                case 3:
                    key_flag = 4;
                    break;
                case 4:
                    key_flag = 5;
                    break;
                case 5:
                    key_flag = 6;
                    break;
                case 6:
                    key_flag = 7;
                    break;
                case 7:
                    key_flag = 8;
                    break;
                case 8:
                    key_flag = 9;
                    break;
                case 9:
                    key_flag = 1;
                    break;
                }
                delayms(100);
            }
        }
        else
        {
            OLED_Show();
            if (!KEY_Read(KEY0)) // K0������?
            {
                switch (key_flag)
                {
                // case 1:
                //     pid2.kp += 1;
                //     break;
                case 1:
                    dir_temp += 1;
                    break;
                // case 2:
                //     pid2.ki += 0.01;
                //     break;
                case 2:
                    dir_KP += 0.1;
                    break;
                // case 3:
                //     pid2.kd += 0.01;
                //     break;
                case 3:
                    dir_Ki += 0.1;
                    break;
                case 4:
                    target_speed += 1;
                    break;
                case 5:
                    big += 1;
                    break;
                case 6:
                    xiao += 1;
                    break;
                case 7:
                    L_Angle += 10;
                    break;
                case 8:
                    R_Angle += 10;
                    break;
                case 9:
                    show_num += 1;
                    OLED_CLS();
                    break;
                }
                delayms(100);
            }
            if (!KEY_Read(KEY1)) // K1������?
            {
                switch (key_flag)
                {
                // case 1:
                //     pid2.kp -= 1;
                //     break;
                case 1:
                    dir_temp -= 1;
                    break;
                // case 2:
                //     pid2.ki -= 0.01;
                //     break;
                case 2:
                    dir_KP -= 0.1;
                    break;
                // case 3:
                //     pid2.kd -= 0.01;
                //     break;
                case 3:
                    dir_Ki -= 0.1;
                    break;
                case 4:
                    target_speed -= 1;
                    break;
                case 5:
                    big -= 1;
                    break;
                case 6:
                    xiao -= 1;
                    break;
                case 7:
                    L_Angle -= 10;
                    break;
                case 8:
                    R_Angle -= 10;
                    break;
                case 9:
                    show_num -= 1;
                    OLED_CLS();
                    break;
                }
                delayms(100);
            }
            if (!KEY_Read(KEY2)) // K2������?
            {
                switch (key_flag)
                {
                case 1:
                    key_flag = 2;
                    break;
                case 2:
                    key_flag = 3;
                    break;
                case 3:
                    key_flag = 4;
                    break;
                case 4:
                    key_flag = 5;
                    break;
                case 5:
                    key_flag = 6;
                    break;
                case 6:
                    key_flag = 7;
                    break;
                case 7:
                    key_flag = 8;
                    break;
                case 8:
                    key_flag = 9;
                    break;
                case 9:
                    key_flag = 1;
                    break;
                }
                delayms(100);
            }
        }
        // printf("%d,%d\n", ECPULSE1, ECPULSE2);
        // printf("%d,%d,%d,%d \n", left_V, left_P, right_V, right_P);
         printf("%d \n", runmod);
        // printf("%d,%d \n", MotorDuty1, MotorDuty2);
        // printf("%d,%d \n", L_rpm, R_rpm);
        // printf("%d,%d \n", L_flag, R_flag);
        // printf("%d,%d \n",pwm_l,pwm_r);
        // printf("%f \n", angle);
        // printf("%d \n", current_speed);
        // printf("%d \n", dis);
        // printf("%d \n" ,distanse);
        // printf("%d \n", Direction_PWM);
        // printf("%d \n",gyroz);
        printf("\n");
    }
}

// ��?��?����
void OLED_show(void)
{
    char txt[30];

    sprintf(txt, "%04d %04d %04d %04d", left_V, left_P, right_P, right_V); // ��?�����?�?���?
    //    sprintf(txt, "%04d %04d %04d %04d", Inductor[0], Inductor[1], Inductor[2], Inductor[3]);
    OLED_P6x8Str(0, 0, (u8 *)txt);

    sprintf(txt, "ERV:%3.0f ERP:%3.0f ", Error_V, Error_P); // ��?����?��?
    OLED_P6x8Str(0, 1, (u8 *)txt);

    sprintf(txt, "dis:%04d t_speed:%03d", dis, target_speed); // ��?dis&speed
    // sprintf(txt, "dis:%04d t_speed:%03d", dis, speed);
    OLED_P6x8Str(0, 2, (u8 *)txt);

    // sprintf(txt, "P:%3.0f I:%1.2f D:%1.2f ", pid2.kp, pid2.ki, pid2.kd); // ��?���PD
    sprintf(txt, "t:%02d dp:%2.1f di:%.3f", dir_temp, dir_KP, dir_Ki); // ��?���PD
    OLED_P6x8Str(0, 3, (u8 *)txt);

    sprintf(txt, "big:%04d sma:%04d ", big, xiao); // 90�?�
    OLED_P6x8Str(0, 4, (u8 *)txt);

    sprintf(txt, "LA:%3.0f RA:%3.0f page:%01d", L_Angle, R_Angle, show_num); // �?�
    OLED_P6x8Str(0, 5, (u8 *)txt);

    sprintf(txt, "run:%01d key:%01d Go:%01d ", runmod, key_flag, Go); // �������?�?? ������PWM
    OLED_P6x8Str(0, 6, (u8 *)txt);

    LED_Ctrl(LED0, RVS);
}

void OLED_show_1(void)
{
    char txt[30];

    sprintf(txt, "bb:%03d bx:%03d", benhuan_big, benhuan_xiao);
    OLED_P6x8Str(0, 0, (u8 *)txt);

    sprintf(txt, "lba:%02d rba:%02d", left_benhuan_angle, right_benhuan_angle);
    OLED_P6x8Str(0, 1, (u8 *)txt);

    sprintf(txt, "page:%01d key:%02d", show_num, key_flag);
    OLED_P6x8Str(0, 2, (u8 *)txt);

    LED_Ctrl(LED0, RVS);
}

float dir_loop()
{
    static float temp = 0;

    gy_Error = (Error_V * (float)dir_temp - (float)gyroz);
    // Giint += gy_Error;
    // temp = gy_Error * dir_KP + Giint * dir_Ki;
    temp = gy_Error * dir_KP + dir_Ki * (gy_Error - last_gy_Error);
    last_gy_Error = gy_Error;
    if (temp > 1500)
    {
        temp = 1500;
    }
    if (temp < -1500)
    {
        temp = -1500;
    }
    return temp;
}

void jiance()
{
    if (left_P > 1500 && left_P < 1800 && left_V + right_V < 1500) // ��90��
    {
        L_flag = 90;
        R_flag = 0;
        angle = 0;
        runmod = 1;
    }
    else if (right_P > 1500 && right_P < 1700 && left_V + right_V < 1500) // ��90��
    {
        L_flag = 0;
        R_flag = 90;
        angle = 0;
        runmod = 2;
    }
    else if (right_P - left_P > 350 && left_V > 1400 && right_V > 1400 && right_P>1900) // ����
    {
        L_flag = 150;
        R_flag = 0;
        speed = target_speed;
        angle = 0;
        runmod = 3;
        L_benhuan_count += 1;
    }
    else if (left_P - right_P > 350 && left_V > 1400 && right_V > 1400 && left_P>1900) // ����
    {
        L_flag = 0;
        R_flag = 150;
        speed = target_speed;
        angle = 0;
        runmod = 5;
        R_benhuan_count += 1;
    }
    else if (left_V + left_P + right_P + right_V < 700) // �������
    {
        speed = 0;
        L_flag = 0;
        R_flag = 0;
    }
    else // ?��
    {
        speed = target_speed;
        Direction_PWM = (short)dir_loop();
        // Direction_PWM = 0;
        L_flag = 1;
        R_flag = 1;
    }
}

void speedcontrol()
{
    if (runmod == 0)
    {
        if (speed_control_count >= 10)
        {
            speed_error = speed - current_speed;
            PidIncCtrl(&pid2, speed_error);
            pwm_l = pid2.out * 0.97;
            pwm_r = pid2.out;
            speed_control_count = 0;
        }
    }
    else if (runmod == 1)
    {
        if (speed_control_count >= 10)
        {
            speed_error = xiao - L_rpm;
            PidIncCtrl(&pid_l, speed_error);
            pwm_l = pid_l.out;
            speed_error = big - R_rpm;
            PidIncCtrl(&pid_r, speed_error);
            pwm_r = pid_r.out;
            Direction_PWM = 0;
            speed_control_count = 0;
        }
    }
    else if (runmod == 2)
    {
        if (speed_control_count >= 10)
        {
            speed_error = big - L_rpm;
            PidIncCtrl(&pid_l, speed_error);
            pwm_l = pid_l.out;
            speed_error = xiao - R_rpm;
            pwm_r = PidIncCtrl(&pid_r, speed_error);
            pwm_r = pid_r.out;
            Direction_PWM = 0;
            speed_control_count = 0;
        }
    }
}

void angular()
{
    Gyro_Get_Raw_data_SPI(&aacx, &aacy, &aacz, &gyrox, &gyroy, &gyroz);
}

unsigned char dis_buff[2];
// ?���?������0��?�?�?��2ms
void timer0_int(void)

    interrupt 1
{
    if (P32 == 1) // ��?�?��??
    {
        Go = 1;
    }
    else
    {
        Go = 0;
    }
    Inductor_Read();
    count += 1; // �??���������50ms����?���??�����
    speed_control_count += 1;
    e_count += 1;
    if (e_count == 5)
    {
        ECPULSE1 = Read_Encoder(1); // ��������?
        ECPULSE2 = Read_Encoder(2); // ��������?
        e_count = 0;
        sum_ECPULSE1 += ECPULSE1;
        sum_ECPULSE2 -= ECPULSE2;
        distanse += (ECPULSE1 - ECPULSE2) / 2;
    }

    L_rpm = ECPULSE1;
    R_rpm = -ECPULSE2;
    current_speed = (L_rpm + R_rpm) / 2;

    if (count >= 10)
    {
        angular();
        angle += gyroz * 0.001;
        angle -= 0.006;
        count = 0;
    }

    /* 获取测量数据 */
    VL53_Read_nByte(VL53ADDR, VL53_REG_DIS, 2, dis_buff);
    /* 转换数据 */
    dis = (dis_buff[0] << 8) | (dis_buff[1]);

    if (Go == 1)
    {
        if (dis > 700 && dis < 800) // ����?��?�����
         {
             runmod = 4;
             distanse = 0;
             angle = 0;
             bizhang_count += 1;
         }

        if (runmod == 0)
        {
            jiance();
        }
        else if (runmod == 1) // ?90
        {
            if (angle > L_Angle)
            {
                runmod = 0;
                PID_Clear(&pid_l);
                PID_Clear(&pid_r);
            }
        }
        else if (runmod == 2) // ��90
        {
            if (angle < -R_Angle)
            {
                runmod = 0;
                PID_Clear(&pid_l);
                PID_Clear(&pid_r);
            }
        }
        else if (runmod == 3) // ����
        {
            if (R_benhuan_count != 0 && L_benhuan_count != 0)
            {
                runmod = 5;
                R_benhuan_count = 0;
            }
            else
            {
                speed_error = benhuan_xiao - L_rpm;
                PidIncCtrl(&pid_l, speed_error);
                pwm_l = pid_l.out;
                speed_error = benhuan_big - R_rpm;
                PidIncCtrl(&pid_r, speed_error);
                pwm_r = pid_r.out;
                if (angle > left_benhuan_angle)
                {
                    runmod = 0;
                }
            }
        }
        else if (runmod == 4) // ����
        {
            Direction_PWM = 0;

            if (bizhang_step_count == 0 && angle > 60) // ����?
            {
                bizhang_step_count += 1;
                sudu_l = 90;
                sudu_r = 30;
            }
            if (angle < 10 && bizhang_step_count == 1) // ����?
            {
                bizhang_step_count += 1;
                sudu_l = 60;
                sudu_r = 60;
                distanse = 0;
            }
            else if (bizhang_step_count == 2 && distanse > 3600) // ����?
            {
                bizhang_step_count += 1;
                sudu_r = 35;
                sudu_l = 85;
                angle = 0;
            }
            else if (angle < -50 && bizhang_step_count == 3) // ����?
            {
                runmod = 0;
                bizhang_count += 1;
            }
            speed_error = sudu_l - L_rpm;
            PidIncCtrl(&pid_l, speed_error);
            pwm_l = pid_l.out;
            speed_error = sudu_r - R_rpm;
            PidIncCtrl(&pid_r, speed_error);
            pwm_r = pid_r.out;
        }
        else if (runmod == 5) // ����
        {
            if (R_benhuan_count != 0 && L_benhuan_count != 0)
            {
                runmod = 3;
                L_benhuan_count = 0;
            }
            else
            {
                speed_error = benhuan_big - L_rpm;
                PidIncCtrl(&pid_l, speed_error);
                pwm_l = pid_l.out;
                speed_error = benhuan_xiao - R_rpm;
                PidIncCtrl(&pid_r, speed_error);
                pwm_r = pid_r.out;
                if (angle < -right_benhuan_angle)
                {
                    runmod = 0;
                }
            }
        }

        speedcontrol();

        // speed_control_count += 1;
        // if (speed_control_count >= 10)
        // {
        //     speed_error = target_speed - current_speed;
        //     PidIncCtrl(&pid2, speed_error);
        //     pwm_l = pid2.out;
        //     pwm_r = pid2.out;
        //     Direction_PWM = 0;
        //     speed_control_count = 0;
        // }
    }
    else
    {
        pwm_l = 0;
        pwm_r = 0;
        Direction_PWM = 0;
        // Direction_PWM = (short)dir_loop();
        runmod = 0;
        count = 0;
        PID_Clear(&pid2);
        PID_Clear(&pid_l);
        PID_Clear(&pid_r);
        Giint = 0;
        bizhang_step_count = 0;
        sudu_l = 30;
        sudu_r = 90;
        L_benhuan_count = 0;
        R_benhuan_count = 0;
        speed_control_count = 0;
    }

    MotorDuty1 = pwm_r + Direction_PWM * 1.07;
    MotorDuty2 = pwm_l - Direction_PWM;

    // �����PWM�?�
    if (MotorDuty1 > 2750)
        MotorDuty1 = 2750;
    else if (MotorDuty1 < -2750)
        MotorDuty1 = -2750; // �?�
    if (MotorDuty2 > 2750)
        MotorDuty2 = 2750;
    else if (MotorDuty2 < -2750)
        MotorDuty2 = -2750; // �?�

    MotorCtrl(MotorDuty1, MotorDuty2); // �����PWM����
}

// ����?��?�?��
void Pin_Init(void)
{
    ADC_Init();
    IIC_Init();
    VL53_Write_Byte(VL53ADDR, VL53L0X_REG_SYSRANGE_START, VL53_STAR);
    MotorInit(MOTOR_FREQUENCY);
    Timer34EncInit();
    Timer0_init();
    PID2_Init();
    PID_R_Init();
    PID_L_Init();
    Soft_SPI_Init();
    //    Gyro_Write_Byte_SPI(ICM_PWR_MGMT1_REG, 0X80); // ��?
    //    delayms(100);                                 // ��?100ms
    //    Gyro_Write_Byte_SPI(ICM_PWR_MGMT1_REG, 0X00); // ����
    //    delayms(100);                                 // ��?100ms
    Gyro_Write_Byte_SPI(ICM_GYRO_CFG_REG, 3 << 3);
    Gyro_Write_Byte_SPI(ICM_ACCEL_CFG_REG, 1 << 3);
    Gyro_Write_Byte_SPI(ICM_SAMPLE_RATE_REG, 1000 / 999);
    Gyro_Write_Byte_SPI(ICM_CFG_REG, 1);
    Gyro_Write_Byte_SPI(ICM_CFG_REG, 0x02);
    Gyro_Write_Byte_SPI(ICM_INT_EN_REG, 0X00);
    Gyro_Write_Byte_SPI(ICM_USER_CTRL_REG, 0X00);
    Gyro_Write_Byte_SPI(ICM_PWR_MGMT1_REG, 0X01);
    Gyro_Write_Byte_SPI(ICM_PWR_MGMT2_REG, 0X00);
    EA = 1;
    angle = 0;
}

/**************
 * ���?��?
 **************/
void Inductor_Read(void)
{
    uint8 i;

    for (i = 0; i < 4; i++)
    {
        value[i][3] = value[i][2];
        value[i][2] = value[i][1];
        value[i][1] = value[i][0];
    }

    /*��?���?��???�������?�*/
    Inductor[0] = (ADC_Read(8) + ADC_Read(8)) / 2;   // ��1
    Inductor[1] = (ADC_Read(9) + ADC_Read(9)) / 2;   // ��2
    Inductor[2] = (ADC_Read(10) + ADC_Read(10)) / 2; // ��2
    Inductor[3] = (ADC_Read(11) + ADC_Read(11)) / 2; // ��1

    value[0][0] = Inductor[0];
    value[1][0] = Inductor[1];
    value[2][0] = Inductor[2];
    value[3][0] = Inductor[3];

    for (i = 0; i < 4; i++)
    {
        if (value[i][0] < 100)
            value[i][0] = 100;
    }

    // ����???�?�
    //    for (i = 0; i < 4; i++)
    //    {
    //        if (Inductor[i] < 120)
    //            Inductor[i] = 120;
    //    }

    // // ��?�� ���� �����?��?��?0~100
    // left_V = (float)((Inductor[0] - 109) / (2300.0 - 109.0)) * 100;  // ��??�����?��
    // left_P = (float)((Inductor[1] - 107) / (2300.0 - 107.0)) * 100;  // ���?45��??�?�?
    // right_P = (float)((Inductor[2] - 110) / (2300.0 - 110.0)) * 100; // �?�45��??�?�?
    // right_V = (float)((Inductor[3] - 123) / (2300.0 - 123)) * 100;   // �???�����?��?

    right_V = (value[3][0] * 5 + value[3][1] * 2 + value[3][2] * 2 + value[3][3]) / 10;
    right_P = (value[2][0] * 5 + value[2][1] * 2 + value[2][2] * 2 + value[2][3]) / 10;
    left_P = (value[1][0] * 5 + value[1][1] * 2 + value[1][2] * 2 + value[1][3]) / 10;
    left_V = (value[0][0] * 5 + value[0][1] * 2 + value[0][2] * 2 + value[0][3]) / 10;

    // ��??����?��
    // Error_V = (left_V - right_V) * 100 / (left_V + right_V); // ��?�����?�?��?
    // Error_P = (left_P - right_P) * 100 / (left_P + right_P); // 45��??�?�?
    // if (Error_V > 100)
    //     Error_V = 100; // ?��?�?�����?
    // else if (Error_V < -100)
    //     Error_V = -100;       // ?��?�?���??

    Error_V = (left_V - right_V) * 100.0 / (left_V + right_V);
    Error_P = (left_P - right_P) * 100.0 / (left_P + right_P);

    sum_V = left_V + right_V; // ��?�����?�����
    sum_P = left_P + right_P; //  45��??�����?
}
