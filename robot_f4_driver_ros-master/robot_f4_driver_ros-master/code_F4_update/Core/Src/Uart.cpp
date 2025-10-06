/*
 * Uart.cpp
 *
 *  Created on: Apr 24, 2025
 *      Author: APC
 */
#include "Uart.h"


// UART_1 for compass // ERROR
// UART_2 for compass
// UART_3 for LIDAR or debug
// UART_4 for ESP or debug

uint16_t but_data ;
uint8_t  rx_data[2];
uint8_t byte_rx;         // Nhận từng byte
uint8_t rx_index = 0;    // Vị trí hiện tại trong buffer
float f1, f2;
bool status_read = true;
bool status_read_esp = true;
//uint32_t rx_index = 0;
Trans_data trans_data;
uint32_t debuggg =0;
// angle
UART1_stages uart1_stages = STAGE_NO_READ_COMPASS;
int16_t value_compass = 0;
int16_t delta_value_compass = 0;
uint8_t Buffer[2];
uint32_t deduggg2 =0;

int16_t compass(){
	static uint32_t time = 0;

	if(uart1_stages == STAGE_NO_READ_COMPASS){
		char data = 'z';
		if(HAL_UART_Transmit_IT(&huart2,(uint8_t *)&data, 1) == HAL_OK){
			time = HAL_GetTick();
			uart1_stages = STAGE_READ_START;
		}
	}else{
		if(HAL_GetTick() - time >= 1000){
			uart1_stages = STAGE_NO_READ_COMPASS;
		}
	}
	return value_compass - delta_value_compass;
}


DataPacket receivedPacket;
uint8_t rxBuffer[sizeof(DataPacket)];
uint8_t rxIndex = 0;
bool packetReady = false;
uint8_t receivedByte;

Data_esp data_uart_esp_rx;
uint8_t rxBuffer_esp[sizeof(Data_esp)];
uint8_t rxIndex_esp = 0;
bool packetReady_esp = false;
uint8_t rx_byte;

Data_esp data_uart_esp_tx;
uint8_t test_size =0;
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
	if (huart->Instance == huart4.Instance){

		 rxBuffer[rxIndex++] = receivedByte; // Lưu byte vào buffer

		 // Nếu nhận đủ struct
		 if (rxIndex >= sizeof(DataPacket)) {
		     memcpy((void*)&receivedPacket, (void*)rxBuffer, sizeof(DataPacket));

		     // Kiểm tra checksum
		     uint8_t calcChecksum = 0;
		     uint8_t* ptr = (uint8_t*)&receivedPacket;
		     for (uint32_t i = 0; i < sizeof(DataPacket) - 1; i++) {
		            calcChecksum ^= ptr[i];
		         }

		     if (calcChecksum == receivedPacket.checksum) {
		             packetReady = true; // Dữ liệu hợp lệ
		     } else {
		           	 packetReady = false;
		     }

		     rxIndex = 0; // Reset buffer
		  }

		        // Tiếp tục nhận byte tiếp theo
		 	 	//debuggg++;
		        HAL_UART_Receive_IT(&huart4, (uint8_t*)&receivedByte, 1);
		    }
	if(huart->Instance == huart2.Instance){

			//mPrintf("receive_okay \n ",0);
			value_compass = (int16_t)((Buffer[0] << 8) | Buffer[1]);
			uart1_stages = STAGE_NO_READ_COMPASS;
			//HAL_UART_Receive_IT(&huart1, (uint8_t*)&Buffer, 2);
		}
	if (huart->Instance == huart3.Instance){
        static uart_state_t rx_state = STATE_WAIT_HEADER1;
        static uint8_t rx_buffer[20];
        static uint8_t rx_index = 0;
        static uint8_t expected_size = 0;

        uint8_t received_byte = rx_byte; // Biến global cho byte nhận được

        switch(rx_state) {
                    case STATE_WAIT_HEADER1:
                        if(received_byte == 0xAA) {
                            rx_state = STATE_WAIT_HEADER2;
                        }
                        break;

                    case STATE_WAIT_HEADER2:
                        if(received_byte == 0xBB) {
                            rx_state = STATE_WAIT_SIZE;
                        } else {
                            rx_state = STATE_WAIT_HEADER1; // Reset nếu sai
                        }
                        break;

                    case STATE_WAIT_SIZE:
                        expected_size = received_byte;
                        rx_index = 0;
                        rx_state = STATE_WAIT_DATA;
                        break;

                    case STATE_WAIT_DATA:
                        rx_buffer[rx_index++] = received_byte;
                        if(rx_index >= expected_size-1) { // why
                            rx_state = STATE_WAIT_CHECKSUM;
                        }
                        break;

                    case STATE_WAIT_CHECKSUM:
                        // Gọi hàm xử lý
                        processData(rx_buffer, expected_size, received_byte);

                        // RESET state cho packet tiếp theo
                        rx_state = STATE_WAIT_HEADER1;
                        rx_index = 0;
                        expected_size = 0;
                        break;
                }
		// Tiếp tục nhận byte tiếp theo
		//debuggg++;
		HAL_UART_Receive_IT(&huart3, (uint8_t*)&rx_byte, 1);
	}
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart){
	if(huart->Instance == huart2.Instance){

		if(uart1_stages == STAGE_RESET_COMPASS){
			//st_reset_angle = true;
			uart1_stages = STAGE_NO_READ_COMPASS;

		}else{

			//mPrintf("trans_okay \n ",0);
			HAL_UART_Receive_IT(&huart2, (uint8_t*)&Buffer, 2);
		}

	}
	if(huart->Instance == huart4.Instance){
		//deduggg2++;
		HAL_UART_Receive_IT(&huart4,(uint8_t*)&receivedByte,1);
	}
	if(huart->Instance == huart3.Instance){
		deduggg2++;
		//static bool active = true;

			HAL_UART_Receive_IT(&huart3,(uint8_t*)&rx_byte,1);


	}
}

void processData(uint8_t* buffer, uint8_t dataSize, uint8_t receivedChecksum){
	// 1. KIỂM TRA CHECKSUM
	    uint8_t calculatedChecksum = 0;
	    for (int i = 0; i < dataSize; i++) {
	        calculatedChecksum ^= buffer[i]; // XOR tất cả bytes
	    }
	    debuggg = receivedChecksum;
	    if (calculatedChecksum != receivedChecksum) {
	    	// thêm cờ debug
	    	debuggg=dataSize;
	        return; // Dừng xử lý nếu checksum sai
	    }

	    // 2. CHUYỂN ĐỔI BUFFER THÀNH STRUCT
	    memcpy(&data_uart_esp_rx, buffer, dataSize); // địa chỉ đích đến / data cần sao chép / size
}
void get_uart(){
	char data = 'o';
	static uint32_t time =0;
	if (status_read) {
		HAL_UART_Transmit_IT(&huart4,(uint8_t *)&data, 1);
		time = HAL_GetTick();
		status_read = false;
	}
	else {
		if (HAL_GetTick() - time >= 50){
			status_read = true;
		}
	}

}
void uart2() {
    static uint32_t time = 0;
    trans_data.v_goc = 15;
    trans_data.v_dai = (really_speed*7.0)/6000;
    if (status_read) {
        // Gửi toàn bộ struct
        HAL_UART_Transmit_IT(&huart4, (uint8_t*)&trans_data, sizeof(trans_data));

        time = HAL_GetTick();
        status_read = false;
    }
    else {
        if (HAL_GetTick() - time >= 100) {
            status_read = true;
        }
    }
}
uint8_t calc_checksum(uint8_t *buf, uint16_t len) {
  uint8_t sum = 0;
  for (uint16_t i = 0; i < len - 1; i++) sum ^= buf[i];
  return sum;
}
void uart_esp(int16_t w, int16_t pwm) {
	static uint32_t current_time =0;

    // Cập nhật dữ liệu struct
    data_uart_esp_tx.w_real = w;
    data_uart_esp_tx.pwm_out = pwm;
    data_uart_esp_tx.kp = 1; //data_uart_esp_rx.kp;
    data_uart_esp_tx.ki = 2;//data_uart_esp_rx.ki;
    data_uart_esp_tx.kd = 3;//data_uart_esp_rx.kd;

    if (HAL_GetTick()- current_time >= 100) {
        // Tạo packet theo đúng protocol nhận
        uint8_t packet[20]; // Đảm bảo đủ lớn
        uint8_t packet_size = 0;

        // Header
        packet[0] = 0xAA; // Head_1
        packet[1] = 0xBB; // Head_2

        // Size (chỉ kích thước data, không bao gồm header và checksum)
        uint8_t data_size = sizeof(Data_esp);
        uint8_t checksum = 0;
                for(int i = 0; i < data_size-1; i++) { // Bắt đầu từ byte data đầu tiên
                    checksum ^= packet[i];
                }
                data_uart_esp_tx.check_sum = checksum;
        packet[2] = data_size; // Size

        // Data
        memcpy(&packet[3], &data_uart_esp_tx, data_size);
        packet_size = data_size + 3;

        // Gửi packet
        HAL_UART_Transmit_IT(&huart3, packet, packet_size);

        status_read_esp = false;
        current_time = HAL_GetTick();
    }
    else {

    }
}

void reset_compass(){
	char flag_reset = 'a';
//	if(st_reset_angle){
//
//		uart5_stages = STAGE_RESET_COMPASS;
		HAL_UART_Transmit(&huart2, (uint8_t*)&flag_reset, 1, 300);
//		st_reset_angle = false;
//	}
	delta_value_compass = value_compass;


//	HAL_UART_Transmit_IT(&huart5, (uint8_t*)&flag_reset, 1);
//	uart5_stages = STAGE_RESET_COMPASS;
}

// function to debug
char buff[40];
void mPrintf(const char *format,...){
	va_list args;
	va_start(args, format);
	vsnprintf(buff, sizeof(buff), format, args);
	va_end(args);
	// UART
	static unsigned long time_trans = 0;
	if (HAL_GetTick() - time_trans >= 300 ){
	HAL_UART_Transmit(&huart3,(uint8_t*)buff,40,1000);
	time_trans = HAL_GetTick();
	}
}

