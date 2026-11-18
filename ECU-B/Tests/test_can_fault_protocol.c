/*
 * 文件名称：test_can_fault_protocol.c
 * 模块作用：验证ECU-B能按当前协议解析三类报文的Alive和故障掩码。
 */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "can_protocol.h"


int main(void)
{
    CAN_Frame_t frame = {0};

    /* 高四位属于保留位，三个解析函数都只能返回低四位。 */
    frame.data[4] = 0xAEU;
    assert(BMS_Unpack301Alive(&frame) == 0x0EU);
    assert(BMS_Unpack302Alive(&frame) == 0x0EU);
    assert(BMS_Unpack303Alive(&frame) == 0x0EU);

    /* 故障掩码按高字节在前的顺序还原。 */
    frame.data[0] = 0x12U;
    frame.data[1] = 0x34U;
    assert(BMS_UnpackFault(&frame) == 0x1234U);

    /* CRC-8/SAE-J1850的标准检查值。 */
    {
        static const uint8_t crc_test_data[] =
        {
            '1', '2', '3', '4', '5',
            '6', '7', '8', '9'
        };

        assert(
            BMS_CalculateCRC8(
                crc_test_data,
                (uint8_t)sizeof(crc_test_data)) ==
            0x4BU);
    }

    puts("ECU-B CAN protocol unpacking test passed");
    return 0;
}
