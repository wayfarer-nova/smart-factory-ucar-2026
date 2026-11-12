#include "MySPI.h"
#include "ivw_defines.h"


#define Length		256 * 9 + 96
uint8_t Greed[] = { 0x93, 0x69, 0x34, 0x92, 0x49, 0x24, 0x92, 0x49, 0x24 };
uint8_t Red[] = {  0x92, 0x49, 0x24, 0x93, 0x69, 0x34, 0x92, 0x49, 0x24 };
uint8_t yellow[] = { 0x92, 0x4D, 0xB6, 0x92, 0x69, 0xB4, 0x92, 0x49, 0x24 };
uint8_t None[] = { 0x92, 0x49, 0x24, 0x92, 0x49, 0x24, 0x92, 0x49, 0x24 };

uint8_t Low[] = {
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,0x00,0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,0x00,0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,0x00,0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,0x00,0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,0x00,0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,0x00,0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,0x00,0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,0x00,0x00
};

uint8_t *Red_Stop[] = { 
	Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red,
	Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red,
	Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red,
	Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red,
	Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red,
	Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red,
	Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red,
	Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red,
	Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red,
	Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red,
	Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red,
	Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red,
	Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red,
	Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red,
	Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red,
	Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red, Red,
	Low
};

uint8_t *yellow_wait[] = {
	yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow,
	yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow,
	yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow,
	yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow,
	yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow,
	yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow,
	yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow,
	yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow,
	yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow,
	yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow,
	yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow,
	yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow,
	yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow,
	yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow,
	yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow,
	yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow, yellow,
	Low
};

uint8_t *Turn_Straight[] = {
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, Greed, Greed, None, None, None, None, None, None, None,
	None, None, None, None, None, None, Greed, Greed, Greed, Greed, None, None, None, None, None, None,
	None, None, None, None, None, Greed, Greed, Greed, Greed, Greed, Greed, None, None, None, None, None,
	None, None, None, None, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, None, None, None, None,
	None, None, None, Greed, Greed, None, None, Greed, Greed, None, None, Greed, Greed, None, None, None,
	None, None, Greed, Greed, None, None, None, Greed, Greed, None, None, None, Greed, Greed, None, None,
	None, Greed, Greed, None, None, None, None, Greed, Greed, None, None, None, None, Greed, Greed, None,
	Greed, Greed, None, None, None, None, None, Greed, Greed, None, None, None, None, None, Greed, Greed,
	None, None, None, None, None, None, None, Greed, Greed, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, Greed, Greed, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, Greed, Greed, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, Greed, Greed, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, Greed, Greed, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, Greed, Greed, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, Greed, Greed, None, None, None, None, None, None, None,
	Low
};

uint8_t *Turn_Right[] = {
	None, None, None, None, None, None, None, None, Greed, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, Greed, Greed,  None, None, None, None, None, None, None,
	None, None, None, None, None, None, Greed, Greed, None, None, None, None, None, None, None, None,
	None, None, None, None, None,  None, None, None, None, Greed, Greed, None, None, None, None, None,
	None, None, None, None, Greed, Greed, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, Greed, Greed, None, None, None,
	None, None, Greed, Greed, None, None, None, None, None, None, None, None, None, None, None, None,
	Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, None, 
	None, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed,
	None, None, None, None, None, None, None, None, None, None, None, None, Greed, Greed, None, None,
	None, None, None, Greed, Greed, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, Greed, Greed, None, None, None, None,
	None, None, None, None, None, Greed, Greed, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, Greed, Greed, None, None, None, None, None, None,
	None, None, None, None, None, None, None, Greed, Greed, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, Greed, None, None, None, None, None, None, None, None,
	Low
};

uint8_t *Turn_Left[] = {
	None, None, None, None, None, None, None, Greed,None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, Greed, Greed, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, Greed, Greed, None, None, None, None, None, None,
	None, None, None, None, None, Greed, Greed, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, Greed, Greed, None, None, None, None,
	None, None, None, Greed, Greed, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, None, Greed, Greed, None, None,
	None, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, 
	Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, Greed, None,
	None, None, Greed, Greed, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, Greed, Greed, None, None, None,
	None, None, None, None, Greed, Greed, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, Greed, Greed, None, None, None, None, None,
	None, None, None, None, None, None, Greed, Greed, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, Greed, Greed, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, Greed, None, None, None, None, None, None, None,
	Low
};

uint8_t *Light_Off[] = {
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	None, None, None, None, None, None, None, None, None, None, None, None, None, None, None, None,
	Low
};


uint8_t Send_Data[Length];

void WS2812B_Init()
{
    MySPI_Init();
}

void WS2812B_Red_Light()
{
    uint32_t i,j,k = 0;
	
	for( j = 0; j <= 256; j++ )
	{
		for( i = 0; i < 9; i++ )
		{
			Send_Data[k] =  Red_Stop[j][i]; 
            k++;
		}
	}
    MySPI_SendByte( Send_Data, Length );
}

void WS2812B_yellow_Light()
{
    uint32_t i,j,k = 0;
	
	for( j = 0; j <= 256; j++ )
	{
		for( i = 0; i < 9; i++ )
		{
			Send_Data[k] = yellow_wait[j][i]; 
            k++;
		}
	} 
    MySPI_SendByte( Send_Data, Length );
}

void WS2812B_Straight()
{
    uint32_t i,j,k = 0;
	
	for( j = 0; j <= 256; j++ )
	{
		for( i = 0; i < 9; i++ )
		{
			Send_Data[k] = Turn_Straight[j][i]; 
            k++;
		}
	} 
    MySPI_SendByte( Send_Data, Length );
}

void WS2812B_Right()
{
    uint32_t i,j,k = 0;
	
	for( j = 0; j <= 256; j++ )
	{
		for( i = 0; i < 9; i++ )
		{
			Send_Data[k] = Turn_Right[j][i]; 
            k++;
		}
	} 
    MySPI_SendByte( Send_Data, Length );
}

void WS2812B_Left()
{
    uint32_t i,j,k = 0;
	
	for( j = 0; j <= 256; j++ )
	{
		for( i = 0; i < 9; i++ )
		{
			Send_Data[k] = Turn_Left[j][i]; 
            k++;
		}
	} 
    MySPI_SendByte( Send_Data, Length );
}

void WS2812B_OFF()
{
	uint32_t i,j,k = 0;
	
	for( j = 0; j <= 256; j++ )
	{
		for( i = 0; i < 9; i++ )
		{
			Send_Data[k] = Light_Off[j][i]; 
            k++;
		}
	} 
    MySPI_SendByte( Send_Data, Length );
}
