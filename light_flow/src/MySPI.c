#include "Driver_SPI.h"
#include "IOMuxManager.h"
#include "PowerManager.h"
#include "lisa_log.h"
#include "xutils.h"
#include "Driver_SPI.h"



extern int8_t PA10_Init_Flag;
extern int8_t CLK_Init_Flag;
extern int8_t SPI_Init_Flag;
extern int8_t Power_Init_Flag;
extern int8_t SendData_Flag;

void MySPI_Init()
{
    void *SPI_Handler = SPI0();
    PA10_Init_Flag = IOMuxManager_PinConfigure( CSK_IOMUX_PAD_A, 10, CSK_IOMUX_FUNC_ALTER4 );        //引脚复用 
    CLK_Init_Flag = IOMuxManager_PinConfigure( CSK_IOMUX_PAD_A, 3, CSK_IOMUX_FUNC_ALTER4 );
    
   
    SPI_Init_Flag = SPI_Initialize(SPI_Handler, NULL, 0);                   //初始化SPI
    Power_Init_Flag = SPI_PowerControl(SPI_Handler, CSK_POWER_FULL);        //电源控制   
    uint32_t control = CSK_SPI_MODE_MASTER |                   
                       CSK_SPI_CPOL0_CPHA0 |  // 模式0
                       CSK_SPI_DATA_BITS(8) |  // 8位数据
                       CSK_SPI_MSB_LSB |        // MSB优先
                       CSK_SPI_TXIO_DMA;

    SPI_Control(SPI_Handler, control, 2250000);      //SPI控制配置
}

void MySPI_SendByte( uint8_t *Byte, uint32_t Len )
{
    SendData_Flag = SPI_Send(SPI0(), Byte, Len);
    SPI_Wait_Done(SPI0());
    //printk( "SendData_Flag = %d\n", SendData_Flag );
}

void MySPI_GetState()
{
    CSK_SPI_STATUS status;
    SPI_GetStatus(SPI0(), &status);

    if (status.bit.no_endint )
    {
        printk("SPI is No\n");
    }
    else printk("SPI is OK\n");
}

void MySPI_Init_State()
{
    printk( "PA10_Init_Flag = %d\n", PA10_Init_Flag );
    printk( "CLK_Init_Flag = %d\n", CLK_Init_Flag );
    printk( "SPI_Init_Flag = %d\n", SPI_Init_Flag );
    printk( "Power_Init_Flag = %d\n", Power_Init_Flag );
    MySPI_GetState();
}
