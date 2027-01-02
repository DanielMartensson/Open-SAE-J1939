/*
 * Transport_Protocol_Data_Transfer.c
 *
 *  Created on: 14 juli 2021
 *      Author: Daniel Mårtensson
 */

#include "Transport_Layer.h"

/* Layers */
#include "../SAE_J1939-81_Network_Management_Layer/Network_Management_Layer.h"
#include "../SAE_J1939-73_Diagnostics_Layer/Diagnostics_Layer.h"
#include "../SAE_J1939-71_Application_Layer/Application_Layer.h"

/*
 * Store the sequence data packages from other ECU
 * PGN: 0x00EB00 (60160)
 */
void SAE_J1939_Read_Transport_Protocol_Data_Transfer(J1939 *j1939, uint8_t SA, uint8_t data[], uint8_t DLC) {
	bool abortCommunication = false;
	/* Save the sequence data */
	j1939->from_other_ecu_tp_dt.sequence_number = data[0];
	j1939->from_other_ecu_tp_dt.from_ecu_address = SA;
	/* Only sequence numbers within the announced package count are valid.
	 * Rejecting 0 also prevents data[0]-1 from wrapping to 255. */
	if (data[0] == 0 || data[0] > j1939->from_other_ecu_tp_cm.number_of_packages_being_transmitted) {
		return;
	}
	/* J1939-21 5.10.4/5.10.1.3: a TP.DT is an 8-byte frame. A short frame is
	 * not a conforming data packet, so do not assemble it. BAM may not abort
	 * (5.10.2.4), while an addressed transfer aborts with reason 0x06. */
	if (DLC != 8) {
		if (j1939->from_other_ecu_tp_cm.control_byte == CONTROL_BYTE_TP_CM_BAM) {
			memset(&j1939->from_other_ecu_tp_dt, 0, sizeof(j1939->from_other_ecu_tp_dt));
			memset(&j1939->from_other_ecu_tp_cm, 0, sizeof(j1939->from_other_ecu_tp_cm));
		} else if (j1939->from_other_ecu_tp_cm.control_byte == CONTROL_BYTE_TP_CM_RTS) {
			j1939->this_ecu_tp_cm.control_byte = CONTROL_BYTE_TP_CM_ABORT;
			j1939->this_ecu_tp_cm.connecting_abort_reason = UNEXPECTED_DT_PACKET;
			j1939->this_ecu_tp_cm.connecting_abort_sender = RESPONDER;
			SAE_J1939_Send_Transport_Protocol_Connection_Management(j1939, SA);
			memset(&j1939->from_other_ecu_tp_dt, 0, sizeof(j1939->from_other_ecu_tp_dt));
			memset(&j1939->from_other_ecu_tp_cm, 0, sizeof(j1939->from_other_ecu_tp_cm));
		}
		return;
	}
	/* A forward sequence-number gap cannot be reassembled in order
	 * (5.10.1.4). BAM discards the session silently (5.10.2.4); the RTS path
	 * keeps its existing BAD_SN abort below. */
	if (j1939->from_other_ecu_tp_cm.control_byte == CONTROL_BYTE_TP_CM_BAM &&
			data[0] > j1939->this_ecu_tp_cm.next_packet_number_transmitted) {
		memset(&j1939->from_other_ecu_tp_dt, 0, sizeof(j1939->from_other_ecu_tp_dt));
		memset(&j1939->from_other_ecu_tp_cm, 0, sizeof(j1939->from_other_ecu_tp_cm));
		return;
	}
	uint8_t i, j, index = data[0] - 1;
	for (i = 1; i < 8; i++){
		j1939->from_other_ecu_tp_dt.data[index*7 + i-1] = data[i]; /* For every package, we send 7 bytes of data where the first byte data[0] is the sequence number */
	}
	
	/* Check if The SN has already been received - NOT APPLICABLE FOR BAM*/
	if (j1939->this_ecu_tp_cm.previous_sequence_numbers[data[0]] == true && j1939->from_other_ecu_tp_cm.control_byte == CONTROL_BYTE_TP_CM_RTS) {
		j1939->this_ecu_tp_cm.control_byte = CONTROL_BYTE_TP_CM_ABORT;
		j1939->this_ecu_tp_cm.connecting_abort_reason = DUPLICATE_SN;
		j1939->this_ecu_tp_cm.connecting_abort_sender = RESPONDER;
		SAE_J1939_Send_Transport_Protocol_Connection_Management(j1939, SA);
		abortCommunication = true;
	} /* Check if the received frame has the correct sequence number - NOT APPLICABLE FOR BAM*/
	else if (j1939->this_ecu_tp_cm.next_packet_number_transmitted != j1939->from_other_ecu_tp_dt.sequence_number && j1939->from_other_ecu_tp_cm.control_byte == CONTROL_BYTE_TP_CM_RTS) {
		j1939->this_ecu_tp_cm.control_byte = CONTROL_BYTE_TP_CM_ABORT;
		j1939->this_ecu_tp_cm.connecting_abort_reason = BAD_SN;
		j1939->this_ecu_tp_cm.connecting_abort_sender = RESPONDER;
		SAE_J1939_Send_Transport_Protocol_Connection_Management(j1939, SA);
		abortCommunication = true;
	}
	/* Check for more abort reasons... */

	if (!abortCommunication) {
		/* After checking, we can put the SN in the previously received SNs */
		j1939->this_ecu_tp_cm.previous_sequence_numbers[data[0]] = true;

		/* Check if we have completed our message - Return = Not completed */
		if (j1939->from_other_ecu_tp_cm.number_of_packages_being_transmitted != j1939->from_other_ecu_tp_dt.sequence_number || j1939->from_other_ecu_tp_cm.number_of_packages_being_transmitted == 0){
			if (j1939->from_other_ecu_tp_cm.control_byte == CONTROL_BYTE_TP_CM_RTS) {
				/* Send new CTS */
				j1939->this_ecu_tp_cm.control_byte = CONTROL_BYTE_TP_CM_CTS;
				j1939->this_ecu_tp_cm.next_packet_number_transmitted++;
				SAE_J1939_Send_Transport_Protocol_Connection_Management(j1939, SA);
			} else if (j1939->from_other_ecu_tp_cm.control_byte == CONTROL_BYTE_TP_CM_BAM &&
					data[0] == j1939->this_ecu_tp_cm.next_packet_number_transmitted) {
				/* Track the next expected SN for a BAM session as well */
				j1939->this_ecu_tp_cm.next_packet_number_transmitted++;
			}
			return;
		}


		/* Our message are complete - Build it and call it complete_data[total_message_size] */
		uint32_t PGN = j1939->from_other_ecu_tp_cm.PGN_of_the_packeted_message;
		uint16_t total_message_size = j1939->from_other_ecu_tp_cm.total_message_size_being_transmitted;
		uint8_t complete_data[MAX_TP_DT] = {0};
		uint16_t inserted_bytes = 0;
		for (i = 0; i < j1939->from_other_ecu_tp_dt.sequence_number; i++){
			for (j = 0; j < 7; j++){
				if (inserted_bytes < total_message_size){
					complete_data[inserted_bytes++] = j1939->from_other_ecu_tp_dt.data[i*7 + j];
				}
			}
		}

		/* Send an end of message ACK back */
		if(j1939->from_other_ecu_tp_cm.control_byte == CONTROL_BYTE_TP_CM_RTS){
			j1939->this_ecu_tp_cm.control_byte = CONTROL_BYTE_TP_CM_EndOfMsgACK;
			j1939->this_ecu_tp_cm.total_number_of_bytes_received = j1939->from_other_ecu_tp_cm.total_message_size_being_transmitted;
			j1939->this_ecu_tp_cm.total_number_of_packages_received = j1939->from_other_ecu_tp_dt.sequence_number;
			SAE_J1939_Send_Transport_Protocol_Connection_Management(j1939, SA);
		}
		/* Check what type of function that message want this ECU to do */
		switch (PGN) {
			case PGN_COMMANDED_ADDRESS:
				SAE_J1939_Read_Commanded_Address(j1939, complete_data);								/* Insert new name and new address to this ECU */
				break;
			case PGN_DM1:
				SAE_J1939_Read_Response_Request_DM1(j1939, SA, complete_data, (total_message_size-2)/4); 	/* Number of DTCs = 4 bytes per DTC excluding 2 bytes for the lamp */
				break;
			case PGN_DM2:
				SAE_J1939_Read_Response_Request_DM2(j1939, SA, complete_data, (total_message_size-2)/4); 	/* Number of DTCs = 4 bytes per DTC excluding 2 bytes for the lamp */
				break;
			case PGN_DM16:
				SAE_J1939_Read_Binary_Data_Transfer_DM16(j1939, SA, complete_data);
				break;
			case PGN_SOFTWARE_IDENTIFICATION:
				SAE_J1939_Read_Response_Request_Software_Identification(j1939, SA, complete_data, inserted_bytes);
				break;
			case PGN_ECU_IDENTIFICATION: {
				j1939->from_other_ecu_identifications.ecu_identification.length_of_each_field =
						total_message_size/4 > MAX_IDENTIFICATION ? MAX_IDENTIFICATION : total_message_size/4;
				SAE_J1939_Read_Response_Request_ECU_Identification(j1939, SA, complete_data);
				break;
			}
			case PGN_COMPONENT_IDENTIFICATION: {
				j1939->from_other_ecu_identifications.component_identification.length_of_each_field =
						total_message_size/4 > MAX_IDENTIFICATION ? MAX_IDENTIFICATION : total_message_size/4;
				SAE_J1939_Read_Response_Request_Component_Identification(j1939, SA, complete_data);
				break;
			}
			case PGN_PROPRIETARY_A:
				SAE_J1939_Read_Response_Request_Proprietary_A(j1939, SA, complete_data, inserted_bytes);
				break;
			case PGN_VEHICLE_IDENTIFICATION:
				SAE_J1939_Read_Response_Request_Vehicle_Identification(j1939, SA, complete_data);
				break;
				/* Add more here */
			default:
				if (((PGN >= PGN_PROPRIETARY_B_START) && (PGN <= PGN_PROPRIETARY_B_END)) ||
					((PGN >= PGN_PROPRIETARY_B2_START) && (PGN <= PGN_PROPRIETARY_B2_END))) {
					SAE_J1939_Read_Response_Request_Proprietary_B(j1939, SA, PGN, complete_data, inserted_bytes);
					}
				break;
		}

		/* Delete TP DT and TP CM */
		memset(&j1939->from_other_ecu_tp_dt, 0, sizeof(j1939->from_other_ecu_tp_dt));
		memset(&j1939->from_other_ecu_tp_cm, 0, sizeof(j1939->from_other_ecu_tp_cm));
	}
}

/*
 * Send sequence data packages to other ECU that we have loaded
 * PGN: 0x00EB00 (60160)
 */
ENUM_J1939_STATUS_CODES SAE_J1939_Send_Transport_Protocol_Data_Transfer(J1939 *j1939, uint8_t DA){
	uint32_t ID = (0x1CEB << 16) | (DA << 8) | j1939->information_this_ECU.this_ECU_address;
	uint8_t i, j, package[8];
	uint16_t bytes_sent = 0;
	ENUM_J1939_STATUS_CODES status = STATUS_SEND_OK;
	switch (j1939->from_other_ecu_tp_cm.control_byte) {
	case CONTROL_BYTE_TP_CM_BAM:
		for (i = 1; i <= j1939->this_ecu_tp_cm.number_of_packages_being_transmitted; i++) {
			package[0] = i; 																	/* Number of package */
			for (j = 0; j < 7; j++) {
				if (bytes_sent < j1939->this_ecu_tp_cm.total_message_size_being_transmitted) {
					package[j + 1] = j1939->this_ecu_tp_dt.data[bytes_sent++];					/* Data that we have collected */
				}
				else {
					package[j + 1] = 0xFF; 														/* Reserved */
				}
			}

			/* Transmit message */
			CAN_Delay(100);																		/* Important CAN delay according to standard */
			status = CAN_Send_Message(ID, package);
			if (status != STATUS_SEND_OK) {
				break;
			}
		}
		break;
	case CONTROL_BYTE_TP_CM_CTS:
		bytes_sent = (j1939->from_other_ecu_tp_cm.next_packet_number_transmitted - 1U) * 7U;
		for (i = 0; i < j1939->from_other_ecu_tp_cm.number_of_packets_to_be_transmitted; i++) {
			uint8_t sequence_number = j1939->from_other_ecu_tp_cm.next_packet_number_transmitted + i;
			if (sequence_number > j1939->this_ecu_tp_cm.number_of_packages_being_transmitted) {
				break;
			}

			package[0] = sequence_number;											/* Next number of package */
			for (j = 0; j < 7; j++) {
				if (bytes_sent < j1939->this_ecu_tp_cm.total_message_size_being_transmitted) {
					package[j + 1] = j1939->this_ecu_tp_dt.data[bytes_sent++];				/* Data that we have collected */
				}
				else {
					package[j + 1] = 0xFF;										/* Reserved */
				}
			}

			/* Transmitt message */
			status = CAN_Send_Message(ID, package);
			if (status != STATUS_SEND_OK) {
				break;
			}
		}
		break;
	}

	return status;
}
