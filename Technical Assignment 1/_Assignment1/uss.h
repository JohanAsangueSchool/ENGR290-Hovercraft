/*
 * Assignment1
 * uss.h
 *
 * Author : Team 11
 */

#ifndef USS_H_
#define USS_H_

/*
* Initialize the USS sensor with triggers.
*/
void USS_Init();

/*
* Start the USS measurement.
*/
void USS_Trigger();

/*
* Convert timer count value to ms.
*/
float USS_Count_Time_Conversion(unsigned long value);

/*
* Convert voltage from ms to cm.
*/
float USS_Time_Length_Conversion(float value);

#endif /* USS_H_ */