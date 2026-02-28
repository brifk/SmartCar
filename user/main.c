/*LLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLL
 【平    台】北京龙邱智能科技STC32G12K128 LQFP64核心板
 【编    写】chiusir
 【E-mail  】chiusir@163.com
 【软件版本】V1.1 版权所有，单位使用请先联系授权
 【最后更新】2022年3月8日
 【相关信息参考下列地址】
 【网    站】http://www.lqist.cn
 【淘宝店铺】http://longqiu.taobao.com
 ------------------------------------------------
 【IDE】STC32
 【Target 】 keil5.2及以上
 【SYS PLL】 35MHz使用内部晶振，通过
=================================================================
stc-isp下载时, 选择时钟 35MHZ
QQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQ*/

#include "include.h"

void sysinit(void);

extern int wptr;
extern char rptr;
extern char buffer[64];

/******************** 主函数 **************************/
void main()
{
	int num = 0;
	// char txt[32];

	sysinit();
	UART4_config(2); // 串口4初始化  蓝牙		5.2  5.3	定时器2
	UART1_config();	 // 串口1初始化	 USB口	3.0  3.1	定时器2		串口波特率设置为38400
	ES = 1;
	EA = 1;
	UART1_PutStr("LQ Uart2 Test !\n ");
	UART4_PutStr("LQ Uart4 Test !\n ");

	GPIO_LED_Init(); // LED初始化
	GPIO_KEY_Init(); // 按键初始化
	OLED_Init();	 // OLED初始化
	OLED_CLS();		 // 清屏
	//  Test_ADC(); // PASS, ADC采集测试函数
	//	Test_GPIO_EXIT_Init();	//PASS, 外部中断测试函数,可用于干簧管
	//	Test_OLED();						//PASS, OLED显示屏测试函数
	//	Test_GPIO_KEY();				//PASS, 按键测试函数
	//	Test_ComKEY_Tft();			//PASS, 测试按键组合，OLED屏幕显示
	//	Test_GPIO_LED();				//PASS, led灯测试函数		核心板上蓝灯->P42  绿灯不要使用
	//	TestEncoder();					//PASS, 编码器测试函数
	//	TestMotor();						//PASS, 电机测试函数默认8701驱动板。如需7971则修改文件中宏定义
	//	TestServo();						//PASS, 舵机测试函数
	//	Test_IIC_Gyro();				//PASS, 陀螺仪测试函数 6050，20689，20602
	//  Test_IIC_LQLSM6DSR();  //PASS,测试LSM6DSR陀螺仪加速度计 IIC通信 1.5接SCL  1.4接SDA ，AD0需接GND
	// Test_SPI_LQLSM6DSR();  //PASS,测试LSM6DSR陀螺仪加速度计 SPI通信 P15_8接SCL  P15_7接SDA  P15_5接AD0  P15_2接CS
	//  Test_IIC_VL53();        //PASS,测试VL53测距模块，  IIC通信 1.5接SCL  1.4接SDA
	//	Test_SPI_Gyro();       //PASS,测试母板IMU陀螺仪接口，测试spi陀螺仪20602、20689  使用时需要将该接口的3v3引脚和板子上其他的3v3引脚相连
	//  Test_CCD(1);            //PASS,测试新版STC母板CCD模块，母板上有两个CCD接口，输入不同参数对应不同的接口
	/*************若上方有测试函数未注释，则程序不会运行到这里，测试函数内部有while(1)*******************/
	 Inductor_Car();

	  while (1)
	  {}
}

void sysinit(void)
{
	WTST = 0;
	P_SW2 |= 0x80; // 使能访问XFR
	CLKDIV = 0;	   // 分频设置
	P_SW2 &= 0x7F;
	RSTCFG |= 1 << 4; // P5.4复位管脚
	P0M1 = 0x40;
	P0M0 = 0;	 // 设置为准双向口,P0.6  0.7为输入口，编码器用
	P0PU = 0x40; // P0.6  0.7使能内部4.1K上拉电阻
	P1M1 = 0;
	P1M0 = 0; // 设置为准双向口
	P3M1 = 0;
	P3M0 = 0; // 设置为准双向口
	P4M1 = 0;
	P4M0 = 0; // 设置为准双向口
	P5M1 = 0;
	P5M0 = 0; // 设置为准双向口
	P6M1 = 0;
	P6M0 = 0; // 设置为准双向口
	P7M1 = 0;
	P7M0 = 0;	 // 设置为准双向口
	P7PU = 0xFF; // 设置为上拉,P7.012为输入口接按键,P7.4567为输出口接电机驱动
	P40 = 0;	 // 打开LED电源
	EA = 1;		 // 打开总中断
}
