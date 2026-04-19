#include "vofa_xieyi.h"
uint8_t TX_Packet[1]={0};//´®¿Ú2·¢ËÍ
uint8_t RX_bit;
void Send_SendString(UART_HandleTypeDef *huart, char *str);
void SendFloat(UART_HandleTypeDef *huart, float d)
{
    char str[6] = {0};
    unsigned int temp = (unsigned int)(d * 100);

    str[0] = temp / 1000 + 48;  // ×ª»»ÎªASCIIÂë
    str[1] = temp / 100 % 10 + 48;
    str[2] = '.';
    str[3] = temp / 10 % 10 + 48;
    str[4] = temp % 10 + 48;
    str[5] = '\0';

    Send_SendString(huart, str);
}
/*------------------ ·¢ËÍ×Ö·û´® -----------------------*/
void Send_SendString(UART_HandleTypeDef *huart, char *str)
{
    uint8_t i = 0;
    do
    {
        HAL_UART_Transmit(huart, (uint8_t *)&str[i], 1, HAL_MAX_DELAY);
        i++;
    } while (str[i] != '\0');
}
uint8_t Serial_RxFlag;
uint8_t Serial_GetRxFlag(void)
{
    if(Serial_RxFlag == 1)
    {
        Serial_RxFlag = 0;
        return 1;
    }
    return 0;
}
void Serial_SendByte(uint8_t Byte)
{
    HAL_UART_Transmit(&huart6, &Byte, 1, HAL_MAX_DELAY);
}
uint32_t Serial_Pow(uint32_t x, uint32_t y)
{
    uint32_t Result = 1;
    while(y--)
    {
        Result = Result * x;
    }
    return Result;
}
void Serial_SendArray(uint8_t *Array, uint16_t Length)
{
    HAL_UART_Transmit(&huart6, Array, Length, HAL_MAX_DELAY);
}
void Serial_SendString(char *String)
{
    uint16_t Length = strlen(String);
    HAL_UART_Transmit(&huart6, (uint8_t *)String, Length, HAL_MAX_DELAY);
}
void Serial_SendNumber(uint32_t Number, uint8_t Length)
{
    uint8_t i;
    for(i = 0; i < Length; i++)
    {
        Serial_SendByte(Number / Serial_Pow(10, Length - i - 1) % 10 + '0');
    }
}
void Serial_SendFloatNumber(float FloatNumber, uint8_t Int_Length, uint8_t Float_Length)
{
    if (FloatNumber >= 0)
    {
        uint32_t Int_num = (uint32_t)FloatNumber;
        uint32_t Float_num = (uint32_t)(FloatNumber * Serial_Pow(10, Float_Length));

        for(int i = 0; i < Int_Length; i++)
        {
            Serial_SendByte(Int_num / Serial_Pow(10, Int_Length - i - 1) % 10 + '0');
        }
        Serial_SendString(".");
        for(int j = 0; j < Float_Length; j++)
        {
            Serial_SendByte(Float_num / Serial_Pow(10, Float_Length - j - 1) % 10 + '0');
        }
    }
    else
    {
        FloatNumber = -FloatNumber;
        uint32_t Int_num = (uint32_t)FloatNumber;
        uint32_t Float_num = (uint32_t)(FloatNumber * Serial_Pow(10, Float_Length));

        Serial_SendString("-");
        for(int i = 0; i < Int_Length; i++)
        {
            Serial_SendByte(Int_num / Serial_Pow(10, Int_Length - i - 1) % 10 + '0');
        }
        Serial_SendString(".");
        for(int j = 0; j < Float_Length; j++)
        {
            Serial_SendByte(Float_num / Serial_Pow(10, Float_Length - j - 1) % 10 + '0');
        }
    }
}
char Serial_RxPacket[100];
uint8_t Serial_TxPacket[100];
void Serial_SendPacket(void)
{
    Serial_SendByte(0xFF);
    Serial_SendArray(Serial_TxPacket, 4);
    Serial_SendByte(0xFE);
}
int fputc(int ch, FILE *f)
{
    Serial_SendByte(ch);
    return ch;
}
void Serial_Printf(char *format, ...)
{
    char String[100];
    va_list arg;
    va_start(arg, format);
    vsprintf(String, format, arg);
    va_end(arg);
    Serial_SendString(String);
}