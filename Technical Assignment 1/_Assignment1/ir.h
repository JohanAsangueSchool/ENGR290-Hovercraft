/*
 * Assignment1
 * ir.h
 *
 * Author : Team 11
 */

#ifndef IR_H_
#define IR_H_

/*
* Initialize the IR sensor with ADC.
*/
void IR_Init();

/*
* Start the ADC conversion.
*/
void IR_ADC_Trigger();

/*
* Convert ADC value to V.
*/
float IR_ADC_Voltage_Conversion(unsigned int value);

/*
* Convert voltage from V to cm.
*/
float IR_Voltage_Length_Conversion(float value);

#endif /* IR_H_ */