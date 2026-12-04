#include "uart_device.h"
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_usart.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "queue.h"
#include "string.h"

#define UART_RX_QUEUE_LEN   100

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart3;

static struct UART_Device *g_cur_uart1_dev; /* 定义这个的目的是判断uart1使用的是中断还是DMA */
struct UART_Device g_stm32_uart1;
struct UART_Device g_stm32_dma_uart1;
struct UART_Device g_stm32_dma_uart3;

/**************************************************************/
/* 使用中断+FreeRTOS队列，信号量 */

struct UART_Data{
    UART_HandleTypeDef *handle;     /* 串口句柄 */
    SemaphoreHandle_t xTxSem;       /* 信号量句柄 */
    QueueHandle_t xRxQueue;         /* 队列句柄 */
    uint8_t rxdatas[100];                 /* 接收数据保存的位置 */
};
/**
 * @brief  UART 发送完成回调：通过信号量通知发送完成事件。
 * @param  huart  本次发送完成的 UART 句柄指针，由 HAL 传入。
 * @note   本函数按中断上下文处理，仅处理 huart1 对应的串口。
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)    
{
    struct UART_Data *data;
    
    if(huart == &huart1)
    {
        data = g_cur_uart1_dev->priv_data;
        
        /* 释放信号量 */
        xSemaphoreGiveFromISR(data->xTxSem, NULL);
    }
    if(huart == &huart3)
    {
        data = g_stm32_dma_uart3.priv_data;
        
        /* 释放信号量 */
        xSemaphoreGiveFromISR(data->xTxSem, NULL);
    }
}
/**
 * @brief  UART 接收完成回调：将接收的数据写入队列，再次启动数据接收。
 * @param  huart  本次接收完成的 UART 句柄指针，由 HAL 传入。
 * @note   本函数按中断上下文处理，仅处理 huart1 对应的串口。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    struct UART_Data *data;
    int len = huart->RxXferSize - huart->RxXferCount;
    if(huart == &huart1)
    {
        data = g_cur_uart1_dev->priv_data;
        /* 写队列 */
        for(int i = 0; i < len; i++)
        {
            xQueueSendFromISR(data->xRxQueue, &data->rxdatas[i], NULL);
        }
        
        /* 再次启动数据的接收 */
        if(g_cur_uart1_dev == &g_stm32_uart1)
            HAL_UART_Receive_IT(data->handle, data->rxdatas, huart->RxXferSize);
        else
            HAL_UARTEx_ReceiveToIdle_DMA(data->handle, data->rxdatas, huart->RxXferSize);
    }
    if(huart == &huart3)
    {
        data = g_stm32_dma_uart3.priv_data;
        /* 写队列 */
        for(int i = 0; i < len; i++)
        {
            xQueueSendFromISR(data->xRxQueue, &data->rxdatas[i], NULL);
        }
        
        /* 再次启动数据的接收 */
        HAL_UARTEx_ReceiveToIdle_DMA(data->handle, data->rxdatas, huart->RxXferSize);
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    struct UART_Data *data;
    int len = Size;
    int r;
    if(huart == &huart1)
    {
        data = g_cur_uart1_dev->priv_data;
        /* 写队列 */
        for(r = g_cur_uart1_dev->r; r < len; r++)
        {
            xQueueSendFromISR(data->xRxQueue, &data->rxdatas[r], NULL);
        }
        g_cur_uart1_dev->r = r;
        if(huart->RxEventType == HAL_UART_RXEVENT_TC)
        {
            g_cur_uart1_dev->r = 0;
        }
        /* 对于 circular dma,无需手动启动DMA */
//        if(huart->RxEventType == HAL_UART_RXEVENT_TC || huart->RxEventType == HAL_UART_RXEVENT_IDLE)
//        {
//            /* 再次启动数据的接收 */
//            HAL_UARTEx_ReceiveToIdle_DMA(data->handle, data->rxdatas, huart->RxXferSize);
//            g_cur_uart1_dev->r = 0;
//        }
    }
    if(huart == &huart3)
    {
        data = g_stm32_dma_uart3.priv_data;
        /* 写队列 */
        for(r = g_stm32_dma_uart3.r; r < len; r++)
        {
            xQueueSendFromISR(data->xRxQueue, &data->rxdatas[r], NULL);
        }
        g_stm32_dma_uart3.r = r;
        if(huart->RxEventType == HAL_UART_RXEVENT_TC)
        {
            g_stm32_dma_uart3.r = 0;
        }
    }
}
/*******************************************************/

/**
 * @brief  串口初始化：创建信号量，队列，并启动首次中断接收。
 * @param  pDev    串口设备指针结构体，其私有数据及 HAL 句柄须已准备好。
 * @param  baud    波特率
 * @param  datas   数据位数
 * @param  parity  校验方式
 * @param  stop    停止位
 * @return 当前固定返回 0，尚未检查资源创建和接收启动是否成功。
 */
static int stm32_uart_init(struct UART_Device *pDev, int baud, int datas, char parity, int stop)
{
    struct UART_Data *data = pDev->priv_data;
    
    g_cur_uart1_dev = pDev;
    
    data->xTxSem = xSemaphoreCreateBinary();
    data->xRxQueue = xQueueCreate(UART_RX_QUEUE_LEN, 1);
    
    /* 启动第一次数据的接收 */
    HAL_UART_Receive_IT(data->handle, data->rxdatas, 1);
    
    return 0;
}
/**
 * @brief  串口发送：启动中断发送，等待信号量发送完成。
 * @param  pDev         串口设备指针结构体，其私有数据及 HAL 句柄须已准备好。
 * @param  datas        发送的数据
 * @param  len          发送长度
 * @param  timeout_ms   等待时间
 * @return 得到信号量返回0，未得到信号量返回-1
 */
static int stm32_uart_send(struct UART_Device *pDev, uint8_t *datas, int len, int timeout_ms)
{
    struct UART_Data *data = pDev->priv_data;
    /* 仅仅是触发中断而已 */
    HAL_UART_Transmit_IT(data->handle, datas, len);
    
    /* 等待发送完毕:等待某个信号量 */
    if (pdTRUE == xSemaphoreTake(data->xTxSem, timeout_ms))
        return 0;
    else
        return -1;
}
/**
 * @brief  串口接收：读取队列得到数据。
 * @param  pDev         串口设备指针结构体，其私有数据及 HAL 句柄须已准备好。
 * @param  datas        接收数据存放的位置
 * @param  timeout_ms   等待时间
 * @return 得到数据返回0，未得到数据返回-1
 */
static int stm32_uart_Recv(struct UART_Device *pDev, uint8_t *datas, int timeout_ms)
{
    struct UART_Data *data = pDev->priv_data;
    /* 读取队列得到数据，中断写队列 */
    if(pdPASS == xQueueReceive(data->xRxQueue, datas, timeout_ms))
        return 0;
    else
        return -1;
}
/* 私有数据结构体 */
static struct UART_Data g_stm32_uart1_data = {
    &huart1,
};
/* 串口设备结构体 */
static struct UART_Device g_stm32_uart1 = {
    "stm32_uart1",
    stm32_uart_init,
    stm32_uart_send,
    stm32_uart_Recv,
    &g_stm32_uart1_data,
};

/**************************************************************/
/* 使用DMA，FreeRTOS队列，信号量 */

static int stm32_dma_uart_init(struct UART_Device *pDev, int baud, int datas, char parity, int stop)
{
    struct UART_Data *data = pDev->priv_data;
    if(pDev == &g_stm32_dma_uart1 || pDev == &g_stm32_uart1)
        g_cur_uart1_dev = pDev;
    
    data->xTxSem = xSemaphoreCreateBinary();
    data->xRxQueue = xQueueCreate(UART_RX_QUEUE_LEN, 1);
    
    /* 启动第一次数据的接收 */
    //HAL_UART_Receive_DMA(data->handle, &data->rxdata, 100);
    HAL_UARTEx_ReceiveToIdle_DMA(data->handle, data->rxdatas, 10);
    
    return 0;
}
/**
 * @brief  串口发送：启动中断发送，等待信号量发送完成。
 * @param  pDev         串口设备指针结构体，其私有数据及 HAL 句柄须已准备好。
 * @param  datas        发送的数据
 * @param  len          发送长度
 * @param  timeout_ms   等待时间
 * @return 得到信号量返回0，未得到信号量返回-1
 */
static int smt32_dma_uart_send(struct UART_Device *pDev, uint8_t *datas, int len, int timeout_ms)
{
    struct UART_Data *data = pDev->priv_data;
    /* 仅仅是触发中断而已 */
    HAL_UART_Transmit_DMA(data->handle, datas, len);
    
    /* 等待发送完毕:等待某个信号量 */
    if (pdTRUE == xSemaphoreTake(data->xTxSem, timeout_ms))
        return 0;
    else
        return -1;
}
/**
 * @brief  串口接收：读取队列得到数据。
 * @param  pDev         串口设备指针结构体，其私有数据及 HAL 句柄须已准备好。
 * @param  datas        接收数据存放的位置
 * @param  timeout_ms   等待时间
 * @return 得到数据返回0，未得到数据返回-1
 */
static int stm32_dma_uart_recv(struct UART_Device *pDev, uint8_t *datas, int timeout_ms)
{
    struct UART_Data *data = pDev->priv_data;
    /* 读取队列得到数据，中断写队列 */
    if(pdPASS == xQueueReceive(data->xRxQueue, datas, timeout_ms))
        return 0;
    else
        return -1;
}

/* 私有数据结构体 */
static struct UART_Data g_stm32_dma_uart1_data = {
    &huart1,
};

static struct UART_Device g_stm32_dma_uart1 = {
    "stm32_dma_uart1",
    stm32_dma_uart_init,
    smt32_dma_uart_send,
    stm32_dma_uart_recv,
    &g_stm32_dma_uart1_data,
};

/**************************************************************/
/* 使用串口3 */

static struct UART_Data g_stm32_dma_uart3_data = {
    &huart3,
};

static struct UART_Device g_stm32_dma_uart3 = {
    "stm32_dma_uart3",
    stm32_dma_uart_init,
    smt32_dma_uart_send,
    stm32_dma_uart_recv,
    &g_stm32_dma_uart3_data,
};

struct UART_Device *g_uart_devs[] = {&g_stm32_uart1, &g_stm32_dma_uart1, &g_stm32_dma_uart3};
/**
 * @brief  发送结构体指针：根据传进来的name判断，返回对应结构体指针。
 * @param  name             结构体名称
 * @return 符合判断返回结构体地址，不符合返回NULL
 */
struct UART_Device *GetUARTDevice(char *name)
{
    int i = 0;
    for(i = 0; i < sizeof(g_uart_devs)/sizeof(g_uart_devs[0]); i++)
    {
        if(0 == strcmp(name, g_uart_devs[i]->name))
            return g_uart_devs[i];
    }
    return NULL;
}

