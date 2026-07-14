/*
 * 蓝牙串口回调处理
 * 功能: 接收APP遥控指令, 解析PID参数
 */
#include "ti_msp_dl_config.h"
#include <string.h>
#include "board.h"
#include "uart_callback.h"

/* 遥控标志变量 */
int Flag_Left, Flag_Right, Flag_Direction = 0, Turn_Flag;

extern uint8_t PID_Send;

#define BT_PACKET_SIZE  200
volatile uint8_t gBTPacket[BT_PACKET_SIZE];     // 接收缓冲区
volatile uint8_t gBTCounts = 0;                  // 接收计数
volatile uint8_t lastBTCounts = 0;               // 上次接收计数
volatile bool gCheckBT;                          // 接收完成标志

uint8_t RecvOverFlag = 0;

void bt_control(uint8_t recv);

/*
 * 配置DMA接收蓝牙数据
 */
void BT_DAMConfig(void) {
    DL_DMA_disableChannel(DMA, DMA_CH0_CHAN_ID);
    DL_DMA_setSrcAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t)(&UART_1_INST->RXDATA));
    DL_DMA_setDestAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t)&gBTPacket[0]);
    DL_DMA_setTransferSize(DMA, DMA_CH0_CHAN_ID, BT_PACKET_SIZE);
    DL_DMA_enableChannel(DMA, DMA_CH0_CHAN_ID);
}

/*
 * 蓝牙数据缓冲区处理
 * 检测数据超时后逐字节处理
 */
void BTBufferHandler(void) {
    uint32_t tick = 0;
    static uint8_t handleflag = 0;
    static uint8_t handleSize = 0;
    static uint8_t lastSize = 0;

    uint8_t recvsize = BT_PACKET_SIZE - DL_DMA_getTransferSize(DMA, DMA_CH0_CHAN_ID);

    if (recvsize != lastSize) {
        handleflag = 1;
        tick = Systick_getTick();
    } else {
        if (((tick - Systick_getTick()) & SysTickMAX_COUNT) >= SysTick_MS(1) && handleflag == 1) {
            handleflag = 0;
            for (uint8_t i = handleSize; i < recvsize; i++)
                bt_control(gBTPacket[i]);
            handleSize = recvsize;
            if (recvsize >= BT_PACKET_SIZE / 2) {
                recvsize = 0;
                handleSize = 0;
                lastSize = 0;
                BT_DAMConfig();
            }
        }
    }
    lastSize = recvsize;
}

/*
 * UART1中断服务函数
 */
void UART_1_INST_IRQHandler(void) {
    switch (DL_UART_Main_getPendingInterrupt(UART_1_INST)) {
        case DL_UART_IIDX_RX:
            gBTPacket[gBTCounts++] = DL_UART_Main_receiveData(UART_1_INST);
            break;
        case DL_UART_MAIN_IIDX_DMA_DONE_RX:
            BT_DAMConfig();
        default:
            break;
    }
}

/*
 * 蓝牙指令解析
 * 根据接收到的字节执行相应操作:
 *   0x41~0x48: 方向控制
 *   0x49~0x4A: 进入方向控制界面
 *   0x4B:      进入转向控制界面
 *   0x58:      加速 (+100mm/s)
 *   0x59:      减速 (-100mm/s)
 *   0x7B~0x7D: PID参数设置
 */
void bt_control(uint8_t recv) {
    static int Usart_Receive = 0;
    static uint8_t Flag_PID, i, j, Receive[50];
    static float Data;

    Usart_Receive = recv;

    if (Usart_Receive == 0x4B)
        Turn_Flag = 1;              // 进入转向控制界面
    else if (Usart_Receive == 0x49 || Usart_Receive == 0x4A)
        Turn_Flag = 0;              // 进入方向控制界面

    if (Turn_Flag == 0) {
        /* 摇杆方向控制 */
        if (Usart_Receive >= 0x41 && Usart_Receive <= 0x48)
            Flag_Direction = Usart_Receive - 0x40;
        else if (Usart_Receive <= 8)
            Flag_Direction = Usart_Receive;
        else
            Flag_Direction = 0;
    } else if (Turn_Flag == 1) {
        /* 转向控制 */
        if (Usart_Receive == 0x43)      Flag_Left = 0, Flag_Right = 1;  // 右旋
        else if (Usart_Receive == 0x47) Flag_Left = 1, Flag_Right = 0;  // 左旋
        else                            Flag_Left = 0, Flag_Right = 0;
        if (Usart_Receive == 0x41 || Usart_Receive == 0x45)
            Flag_Direction = Usart_Receive - 0x40;
        else
            Flag_Direction = 0;
    }

    /* 速度调节 */
    if (Usart_Receive == 0x58) RC_Velocity = RC_Velocity + 100;  // 加速
    if (Usart_Receive == 0x59) RC_Velocity = RC_Velocity - 100;  // 减速
    /* PID参数设置 */
    if (Usart_Receive == 0x7B) Flag_PID = 1;    // 开始接收
    if (Usart_Receive == 0x7D) Flag_PID = 2;    // 接收完成
    if (Flag_PID == 1) {
        Receive[i] = Usart_Receive;
        i++;
    }
    if (Flag_PID == 2) {
        if (Receive[3] == 0x50)
            PID_Send = 1;
        else if (Receive[1] != 0x23) {
            for (j = i; j >= 4; j--) {
                Data += (Receive[j - 1] - 48) * pow(10, i - j);
            }
            switch (Receive[1]) {
                case 0x30: Velocity_KP = Data;    break;
                case 0x31: Velocity_KI = Data;    break;
                case 0x32: BaseSpeed = Data;       break;
                case 0x33: Turn90Angle = Data;     break;
                case 0x34: TurnMaxAngle = Data;    break;
                case 0x35: TurnMidAngle = Data;    break;
                case 0x36: TurnMinAngle = Data;    break;
                case 0x37: ForwardLimit = Data;    break;
                case 0x38: break;
            }
        }
        Flag_PID = 0;
        i = 0;
        j = 0;
        Data = 0;
        memset(Receive, 0, sizeof(uint8_t) * 50);
    }
}
