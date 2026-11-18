/*
 * 文件名称：test_can_fault_protocol.c
 *
 * 模块作用：
 * 在电脑上验证ECU-A的CAN应用层协议打包结果。
 *
 * 验证内容：
 * 1. CRC-8/SAE-J1850算法是否正确；
 * 2. 0x301电压状态报文的字节布局、Alive Counter和CRC；
 * 3. 0x302温度报文的字节布局、Alive Counter和CRC；
 * 4. 0x303故障报文的字节布局、Alive Counter和CRC；
 * 5. 0x304电流/功率报文的有符号编码、Alive Counter和CRC。
 */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "can_protocol.h"


int main(void)
{
    CAN_Frame_t frame = {0};

    /* CRC-8/SAE-J1850标准校验数据："123456789"必须得到0x4B。 */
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

    /*
     * 验证0x301：3482mV=0x0D9A，SOH=88，状态=3。
     * Alive输入0x1E时只允许低四位0x0E进入报文。
     */
    BMS_PackVoltage(
        &frame,
        3482U,
        88U,
        CAN_STATUS_MONITOR,
        0x1EU);

    assert(frame.id == CAN_ID_BMS_VOLTAGE);
    assert(frame.dlc == 8U);
    assert(frame.data[0] == 0x0DU);
    assert(frame.data[1] == 0x9AU);
    assert(frame.data[2] == 0x58U);
    assert(frame.data[3] == CAN_STATUS_MONITOR);
    assert(frame.data[4] == 0x0EU);
    assert(frame.data[5] == 0x00U);
    assert(frame.data[6] == 0x00U);
    assert(frame.data[7] ==
           BMS_CalculateCRC8(frame.data, 7U));
    assert(BMS_UnpackVoltageSoh(&frame) == 88U);
    assert(BMS_Unpack301Alive(&frame) == 0x0EU);

    /*
     * 验证0x302：25℃=0x19。
     * Alive输入0x13时只允许低四位0x03进入报文。
     */
    BMS_PackTemp(
        &frame,
        25U,
        0x13U);

    assert(frame.id == CAN_ID_BMS_TEMP);
    assert(frame.dlc == 8U);
    assert(frame.data[0] == 0x19U);
    assert(frame.data[1] == 0x00U);
    assert(frame.data[2] == 0x00U);
    assert(frame.data[3] == 0x00U);
    assert(frame.data[4] == 0x03U);
    assert(frame.data[5] == 0x00U);
    assert(frame.data[6] == 0x00U);
    assert(frame.data[7] == 0xB0U);
    assert(BMS_Unpack302Alive(&frame) == 0x03U);

    /*
     * 验证0x303：故障掩码0x1234按高字节在前发送。
     * Alive输入0x15时只允许低四位0x05进入报文。
     */
    BMS_PackFault(
        &frame,
        0x1234U,
        0x15U);

    assert(frame.id == CAN_ID_BMS_FAULT);
    assert(frame.dlc == 8U);
    assert(frame.data[0] == 0x12U);
    assert(frame.data[1] == 0x34U);
    assert(frame.data[2] == 0x00U);
    assert(frame.data[3] == 0x00U);
    assert(frame.data[4] == 0x05U);
    assert(frame.data[5] == 0x00U);
    assert(frame.data[6] == 0x00U);
    assert(frame.data[7] == 0xB9U);
    assert(BMS_UnpackFault(&frame) == 0x1234U);
    assert(BMS_Unpack303Alive(&frame) == 0x05U);

    /*
     * 验证0x304：-125mA和-500mW都使用16位二进制补码，SOC=65，
     * Alive输入0x1B时只保留低四位0x0B。
     */
    BMS_PackCurrent(
        &frame,
        -125,
        -500,
        65U,
        0x1BU);

    assert(frame.id == CAN_ID_BMS_CURRENT);
    assert(frame.dlc == 8U);
    assert(frame.data[0] == 0xFFU);
    assert(frame.data[1] == 0x83U);
    assert(frame.data[2] == 0xFEU);
    assert(frame.data[3] == 0x0CU);
    assert(frame.data[4] == 0x0BU);
    assert(frame.data[5] == 65U);
    assert(frame.data[6] == 0x00U);
    assert(frame.data[7] ==
           BMS_CalculateCRC8(frame.data, 7U));
    assert(BMS_UnpackCurrentMa(&frame) == -125);
    assert(BMS_UnpackPowerMw(&frame) == -500);
    assert(BMS_UnpackCurrentSoc(&frame) == 65U);
    assert(BMS_Unpack304Alive(&frame) == 0x0BU);

    /* 超过int16范围时必须饱和，不能截断后改变符号。 */
    BMS_PackCurrent(&frame, 50000L, -50000L, 0xFFU, 0U);
    assert(BMS_UnpackCurrentMa(&frame) == 32767);
    assert(BMS_UnpackPowerMw(&frame) == -32768);

    puts("ECU-A CAN protocol packing test passed");
    return 0;
}
