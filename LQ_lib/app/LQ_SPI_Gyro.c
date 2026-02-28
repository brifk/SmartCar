/*LLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLL
 ï¿½ï¿½Æ½    Ì¨ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ü¿Æ¼ï¿½STC32G12K128 LQFP64ï¿½ï¿½ï¿½Ä°ï¿½
 ï¿½ï¿½ï¿½ï¿½    Ð´ï¿½ï¿½chiusir
 ï¿½ï¿½E-mail  ï¿½ï¿½chiusir@163.com
 ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½æ±¾ï¿½ï¿½V1.1 ï¿½ï¿½È¨ï¿½ï¿½ï¿½Ð£ï¿½ï¿½ï¿½Î»Ê¹ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ïµï¿½ï¿½È¨
 ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Â¡ï¿½2023ï¿½ï¿½11ï¿½ï¿½20ï¿½ï¿½
 ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ï?ï¿½Î¿ï¿½ï¿½ï¿½ï¿½Ðµï¿½Ö·ï¿½ï¿½
 ï¿½ï¿½ï¿½ï¿½    Õ¾ï¿½ï¿½http://www.lqist.cn
 ï¿½ï¿½ï¿½Ô±ï¿½ï¿½ï¿½ï¿½Ì¡ï¿½http://longqiu.taobao.com
 ------------------------------------------------
 ï¿½ï¿½IDEï¿½ï¿½STC32
 ï¿½ï¿½Target ï¿½ï¿½ keil5.2ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½
 ï¿½ï¿½SYS PLLï¿½ï¿½ 35MHzÊ¹ï¿½ï¿½ï¿½Ú²ï¿½ï¿½ï¿½ï¿½ï¿½Í¨ï¿½ï¿½
=================================================================
stc-ispï¿½ï¿½ï¿½ï¿½Ê±, Ñ¡ï¿½ï¿½Ê±ï¿½ï¿½ 35MHZ
QQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQ*/

#include "include.h"

#define MPU_ADDR 0x68 // SPIÐ´ï¿½ï¿½Ê±ï¿½Äµï¿½Ö·ï¿½Ö½ï¿½ï¿½ï¿½ï¿½Ý£ï¿½+1Îªï¿½ï¿½È¡

unsigned char SPI_ICM20602 = 0;
unsigned char SPI_ICM20689 = 0;
unsigned char SPI_MPU9250 = 0;
unsigned char SPI_ICM42605 = 0;
unsigned char SPI_errorid = 0;

unsigned char Gyro_ID_SPI = 0;

unsigned char Gyro_Read_Byte_SPI(unsigned char reg);

signed short aacx_spi, aacy_spi, aacz_spi;    // ï¿½ï¿½ï¿½Ù¶È´ï¿½ï¿½ï¿½ï¿½ï¿½Ô­Ê¼ï¿½ï¿½ï¿½ï¿½
signed short gyrox_spi, gyroy_spi, gyroz_spi; // ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ô­Ê¼ï¿½ï¿½ï¿½ï¿½
short magx_spi, magy_spi, magz_spi;

float GYRO_Speed_X = 0; // ï¿½ï¿½ï¿½ï¿½ï¿½Ç¼ï¿½ï¿½ï¿½ï¿½ï¿½Ù¶ï¿?
float GYRO_Speed_Y = 0; // ï¿½ï¿½ï¿½ï¿½ï¿½Ç¼ï¿½ï¿½ï¿½ï¿½ï¿½Ù¶ï¿?
float GYRO_Speed_Z = 0; // ï¿½ï¿½ï¿½ï¿½ï¿½Ç¼ï¿½ï¿½ï¿½ï¿½ï¿½Ù¶ï¿?
float GYRO_Ang_X = 0;   // ï¿½ï¿½ï¿½ï¿½ï¿½Ç»ï¿½ï¿½Ö½Ç¶ï¿½
float GYRO_Ang_Y = 0;   // ï¿½ï¿½ï¿½ï¿½ï¿½Ç»ï¿½ï¿½Ö½Ç¶ï¿½
float GYRO_Ang_Z = 0;   // ï¿½ï¿½ï¿½ï¿½ï¿½Ç»ï¿½ï¿½Ö½Ç¶ï¿½
float ACCEL_Ang_X = 0;  // ï¿½ï¿½ï¿½Ù¶È¼Æ·ï¿½ï¿½ï¿½ï¿½Ð½Ç¶ï¿½Öµ
float ACCEL_Ang_Y = 0;  // ï¿½ï¿½ï¿½Ù¶È¼Æ·ï¿½ï¿½ï¿½ï¿½Ð½Ç¶ï¿½Öµ
float ACCEL_Ang_Z = 0;  // ï¿½ï¿½ï¿½Ù¶È¼Æ·ï¿½ï¿½ï¿½ï¿½Ð½Ç¶ï¿½Öµ
float ACC_GYRO_Ang_Y = 0;
float temp_p = 0;

// ï¿½Ç¾ï¿½ï¿½ó¿¨¶ï¿½ï¿½ï¿½ï¿½Ë²ï¿½ï¿½ï¿½ï¿½ï¿½Ð©ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ã¸ï¿½
float Peried = 1 / 185.0; // 150			//ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½
float KalmanGain = 1.5;   // ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½1.5
float Q = 2;              // ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½2.0		Ô½Ð¡ï¿½ï¿½ï¿½ï¿½Ô½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ù¼ï¿½ï¿½Ù¶È¼ï¿½Ô½ï¿½ï¿½Ô½Æ½ï¿½ï¿½   2.5
float R = 1.1;            // ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½5000.0	Ô½Ð¡ï¿½ï¿½ï¿½Ù¼ï¿½ï¿½Ù¶È¼ï¿½Ô½ï¿½ï¿½           3
float g_AngleOfCar;

/**
 * @brief   ï¿½ï¿½È¡ï¿½ï¿½ï¿½ï¿½ï¿½Çµï¿½ï¿½è±¸ID
 *
 * @param   void
 *
 * @retur   void
 *
 * @note
 *
 * @see      Gyro_Chose();
 *
 * @date     2021/7/12 ï¿½ï¿½ï¿½ï¿½Ò»
 */
unsigned char Gyro_Chose_SPI(void)
{
    Gyro_ID_SPI = Gyro_Read_Byte_SPI(WHO_AM_I);
    switch (Gyro_ID_SPI)
    {
    case 0x12:
        SPI_ICM20602 = 1;
        break;
    case 0x71:
        SPI_MPU9250 = 1;
        break;
    case 0x98:
        SPI_ICM20689 = 1;
        break;
    case 0x42:
        SPI_ICM42605 = 1;
        break;
    default:
        SPI_errorid = 1;
        return Gyro_ID_SPI;
    }
    return Gyro_ID_SPI;
}

unsigned char Gyro_Read_Byte_SPI(unsigned char reg)
{
    uint8 buff[2];
    buff[0] = reg | 0x80; // ï¿½È·ï¿½ï¿½Í¼Ä´ï¿½ï¿½ï¿½

    Soft_SPI_ReadWriteNbyte(buff, 2);

    return buff[1];
}

void ICM_Read_Len(uint8_t reg, uint8_t len, uint8_t *buf)
{
    buf[0] = reg | 0x80;
    /* Ð´ï¿½ï¿½Òªï¿½ï¿½ï¿½Ä¼Ä´ï¿½ï¿½ï¿½ï¿½ï¿½Ö· */
    Soft_SPI_ReadWriteNbyte(buf, len + 1);
}

void Gyro_Write_Byte_SPI(uint8_t reg, uint8_t value)
{
    uint8_t buff[2];

    buff[0] = reg;   // ï¿½È·ï¿½ï¿½Í¼Ä´ï¿½ï¿½ï¿½
    buff[1] = value; // ï¿½Ù·ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½

    Soft_SPI_ReadWriteNbyte(buff, 2); // ï¿½ï¿½ï¿½ï¿½buffï¿½ï¿½ï¿½ï¿½ï¿½Ý£ï¿½ï¿½ï¿½ï¿½É¼ï¿½ï¿½ï¿½ buffï¿½ï¿½
}

unsigned char Gyro_Get_Raw_data_SPI(short *ax, short *ay, short *az, short *gx, short *gy, short *gz)
{
    unsigned char buf[15];
    ICM_Read_Len(ICM_ACCEL_XOUTH_REG, 14, buf);

    *ax = ((uint16)buf[1] << 8) | buf[2];
    *ay = ((uint16)buf[3] << 8) | buf[4];
    *az = ((uint16)buf[5] << 8) | buf[6];
    *gx = ((uint16)buf[9] << 8) | buf[10];
    *gy = ((uint16)buf[11] << 8) | buf[12];
    *gz = ((uint16)buf[13] << 8) | buf[14];
    return 0;
}
// ï¿½ï¿½ï¿½ï¿½Ä¸ï¿½ï¿½IMUï¿½ï¿½ï¿½ï¿½ï¿½Ç½Ó¿Ú£ï¿½ï¿½ï¿½ï¿½ï¿½spiï¿½ï¿½ï¿½ï¿½ï¿½ï¿½20602ï¿½ï¿½20689  Ê¹ï¿½ï¿½Ê±ï¿½ï¿½Òªï¿½ï¿½ï¿½Ã½Ó¿Úµï¿½3v3ï¿½ï¿½ï¿½ÅºÍ°ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½3v3ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½
void KalmanFilter(void);
void Test_SPI_Gyro(void)
{
    // signed short accelerat_X, accelerat_Y, accelerat_Z;
    // signed short gyro_X, gyro_Y, gyro_Z;
    unsigned char res;
    char txt[30];
    float angle_z = 0;
    float delta_t = 0.02;
    int init_gz = 0;

    Soft_SPI_Init();

    delayms(500);
    OLED_Init(); // LCD³õÊ¼»¯
    OLED_CLS();  // LCDÇåÆÁ

    res = Gyro_Chose_SPI();
    OLED_P14x16Str(8, 0, (unsigned char *)"±±¾©ÁúÇñÖÇÄÜ¿Æ¼¼"); // ×Ö·û´®ÏÔÊ¾
    sprintf(txt, "ID:0X%2x", res);
    OLED_P6x8Str(70, 2, txt); // ×Ö·û´®ÏÔÊ¾
    if (res == 0xff)
    {
        sprintf(txt, "Gyro init error", res);
        OLED_P6x8Str(5, 4, txt); // ×Ö·û´®ÏÔÊ¾
        while (1)
            ;
    }

    Gyro_Write_Byte_SPI(ICM_PWR_MGMT1_REG, 0X80); // ¸´Î»
    //delayms(100);                                 // ÑÓÊ±100ms
    Gyro_Write_Byte_SPI(ICM_PWR_MGMT1_REG, 0X00); // »½ÐÑ
    //delayms(100);                                 // ÑÓÊ±100ms

    Gyro_Write_Byte_SPI(ICM_GYRO_CFG_REG, 3 << 3);        // ÉèÖÃÍÓÂÝÒÇÂúÁ¿³Ì·¶Î§
    Gyro_Write_Byte_SPI(ICM_ACCEL_CFG_REG, 1 << 3);       // ÉèÖÃ¼ÓËÙ¶È´«¸ÐÆ÷ÂúÁ¿³Ì·¶Î§
    Gyro_Write_Byte_SPI(ICM_SAMPLE_RATE_REG, 1000 / 999); // ÉèÖÃÊý×ÖµÍÍ¨ÂË²¨Æ÷
    Gyro_Write_Byte_SPI(ICM_CFG_REG, 1);                  // ÉèÖÃÊý×ÖµÍÍ¨ÂË²¨Æ÷
    Gyro_Write_Byte_SPI(ICM_CFG_REG, 0x02);               // ÉèÖÃÊý×ÖµÍÍ¨ÂË²¨Æ÷   98hz
    Gyro_Write_Byte_SPI(ICM_INT_EN_REG, 0X00);            // ¹Ø±ÕËùÓÐÖÐ¶Ï
    Gyro_Write_Byte_SPI(ICM_USER_CTRL_REG, 0X00);         // I2CÖ÷Ä£Ê½¹Ø±Õ
    Gyro_Write_Byte_SPI(ICM_PWR_MGMT1_REG, 0X01);         // ÉèÖÃCLKSEL,PLL XÖáÎª²Î¿¼
    Gyro_Write_Byte_SPI(ICM_PWR_MGMT2_REG, 0X00);         // ¼ÓËÙ¶ÈÓëÍÓÂÝÒÇ¶¼¹¤×÷

    while (1)
    {
        Gyro_Get_Raw_data_SPI(&aacx, &aacy, &aacz, &gyrox, &gyroy, &gyroz);
        sprintf((char *)txt, "ax:%06d", aacx);
        OLED_P6x8Str(0, 2, txt);
        sprintf((char *)txt, "ay:%06d", aacy);
        OLED_P6x8Str(0, 3, txt);
        sprintf((char *)txt, "az:%06d", aacz);
        OLED_P6x8Str(0, 4, txt);
        sprintf((char *)txt, "gx:%06d", gyrox);
        OLED_P6x8Str(0, 5, txt);
        sprintf((char *)txt, "gy:%06d", gyroy);
        OLED_P6x8Str(0, 6, txt);
        sprintf((char *)txt, "gz:%06d", gyroz);
        OLED_P6x8Str(0,7, txt);
       //  printf("ax:%d,ay:%d,az:%d,gx:%d,gy:%d,gz:%d \n", aacx, aacy, aacz, gyrox, gyroy, gyroz);
        printf("%d \n",gyroz);
        angle_z +=  delta_t * gyroz *0.001 * 180 / 3.14;
        printf("%f \n",angle_z);
        delayms(20);
        
    }
}

/**
 * @file		ï¿½Ç¾ï¿½ï¿½ó¿¨¶ï¿½ï¿½ï¿½ï¿½Ë²ï¿½
 * @note      	ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ù¶ï¿½g_fAngleSpeed[0]ï¿½ï¿½ï¿½Ç¶ï¿½g_fAngleOfAcce
 * @note      	ï¿½Ãµï¿½È«ï¿½Ö±ï¿½ï¿½ï¿½g_AngleOfCar
 * @date
 */
void KalmanFilter(void)
{
    // ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ë²ï¿½ï¿½Ö²ï¿½ï¿½ï¿½ï¿½ï¿½
    static float Priori_Estimation = 0;     // ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿?
    static float Posterior_Estimation = 0;  // ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿?
    static float Priori_Convariance = 0;    // ï¿½ï¿½ï¿½é·½ï¿½ï¿½
    static float Posterior_Convariance = 0; // ï¿½ï¿½ï¿½é·½ï¿½ï¿½

    // yl_IIC_LSM60DSR_Read(&Acc_X,&Acc_Y,&Acc_Z,&Gyro_X,&Gyro_Y,&Gyro_Z);
    GYRO_Speed_Y = (float)((gyrox) * 0.00032); // ×ªï¿½ï¿½Ïµï¿½ï¿½0.00018ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½   0.00015
    GYRO_Ang_Y += GYRO_Speed_Y;                // ï¿½ï¿½ï¿½Ö½Ç¶ï¿½
    ACCEL_Ang_Y = atan2((float)aacz, (float)aacy) * (180.0 / 3.1415);
    temp_p = (ACCEL_Ang_Y - GYRO_Ang_Y) * 0.025; // ï¿½Úºï¿½Ïµï¿½ï¿½  //0.025
    GYRO_Ang_Y = GYRO_Ang_Y + temp_p;
    ACC_GYRO_Ang_Y = GYRO_Ang_Y;

    // ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ë²ï¿½
    // 1.Ê±ï¿½ï¿½ï¿½ï¿½ï¿?(Ô¤ï¿½ï¿½) : X(k|k-1) = A(k,k-1)*X(k-1|k-1) + B(k)*u(k)
    Priori_Estimation = Posterior_Estimation + GYRO_Speed_Y * Peried; // ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Æ£ï¿½ï¿½ï¿½ï¿½Ö»ï¿½Ã½Ç¶ï¿½     //g_fAngleSpeed[0]
    // 2.ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ð­ï¿½ï¿½ï¿½ï¿½  : P(k|k-1) = A(k,k-1)*P(k-1|k-1)*A(k,k-1)'+Q(k)
    Priori_Convariance = (float)sqrt(Posterior_Convariance * Posterior_Convariance + Q * Q);

    //  ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Æ£ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿?
    // 1.ï¿½ï¿½ï¿½ã¿¨ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½  : K(k) = P(k|k-1)*H(k)' / (H(k)*P(k|k-1)*H(k)' + R(k)) /
    KalmanGain = (float)sqrt(Priori_Convariance * Priori_Convariance / (Priori_Convariance * Priori_Convariance + R * R));
    // 2.ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½(Ð£ï¿½ï¿½): X(k|k) = X(k|k-1)+K(k)*(Z(k)-H(k)*X(k|k-1))
    Posterior_Estimation = Priori_Estimation + KalmanGain * (GYRO_Ang_Y - Priori_Estimation); /////g_fAngleOfAcce
    // 3.ï¿½ï¿½ï¿½Âºï¿½ï¿½ï¿½Ð­ï¿½ï¿½ï¿½ï¿½  : P(k|k) =ï¿½ï¿½I-K(k)*H(k)ï¿½ï¿½*P(k|k-1)
    Posterior_Convariance = (float)sqrt((1 - KalmanGain) * Priori_Convariance * Priori_Convariance);
    // ï¿½Ãµï¿½ï¿½ï¿½ï¿½Õ½Ç¶ï¿½
    g_AngleOfCar = Posterior_Estimation;
}
