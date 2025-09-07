#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>

#include <math.h> //included to support power function
#include "lcd.c"

void port_init();
void timer5_init();
void velocity(unsigned char, unsigned char);
void motors_delay();
void line_follow(unsigned int);
void line_follow_park(unsigned int);
void sensor_read_place();
void sensor_read_state();
void identifying_slots();
void final_display();
void identifying_parking_place();
void buzz();

unsigned char sharp, distance, adc_reading;
unsigned int state_value,place_value;
unsigned char ADC_Conversion(unsigned char);
unsigned char ADC_Value;
unsigned char flag = 0;
unsigned char Left_white_line = 0;
unsigned char Center_white_line = 0;
unsigned char Right_white_line = 0;
unsigned int n=0;
unsigned long int ShaftCountLeft = 0; //to keep track of left position encoder 
unsigned long int ShaftCountRight = 0; //to keep track of right position encoder
unsigned int Degrees; //to accept angle in degrees for turning
unsigned char z;
unsigned int a1=0,a2=0,b1=0,b2=0,a=0,b=0,j=0,l=0,p=0;
unsigned int V[9],R[9],A[9],O[9],res_avi[9],vis_avi[9];


void buzzer_pin_config (void)
{
 DDRC = DDRC | 0x08;		//Setting PORTC 3 as output
 PORTC = PORTC & 0xF7;		//Setting PORTC 3 logic low to turnoff buzzer
}

//Function to configure INT4 (PORTE 4) pin as input for the left position encoder
void left_encoder_pin_config (void)
{
 DDRE  = DDRE & 0xEF;  //Set the direction of the PORTE 4 pin as input
 PORTE = PORTE | 0x10; //Enable internal pull-up for PORTE 4 pin
}

//Function to configure INT5 (PORTE 5) pin as input for the right position encoder
void right_encoder_pin_config (void)
{
 DDRE  = DDRE & 0xDF;  //Set the direction of the PORTE 4 pin as input
 PORTE = PORTE | 0x20; //Enable internal pull-up for PORTE 4 pin
}


//Function to configure LCD port
void lcd_port_config (void)
{
 DDRC = DDRC | 0xF7; //all the LCD pin's direction set as output
 PORTC = PORTC & 0x80; // all the LCD pins are set to logic 0 except PORTC 7
}

//ADC pin configuration
void adc_pin_config (void)
{
 DDRF = 0x00; 
 PORTF = 0x00;
 DDRK = 0x00;
 PORTK = 0x00;
}

//Function to configure ports to enable robot's motion
void motion_pin_config (void) 
{
 DDRA = DDRA | 0x0F;
 PORTA = PORTA & 0xF0;
 DDRL = DDRL | 0x18;   //Setting PL3 and PL4 pins as output for PWM generation
 PORTL = PORTL | 0x18; //PL3 and PL4 pins are for velocity control using PWM.
}

//Function to Initialize PORTS
void port_init()
{
	buzzer_pin_config();
	lcd_port_config();
	adc_pin_config();
	motion_pin_config();	
	left_encoder_pin_config(); //left encoder pin config
	right_encoder_pin_config(); //right encoder pin config	

}

void buzzer_on (void)
{
 unsigned char port_restore = 0;
 port_restore = PINC;
 port_restore = port_restore | 0x08;
 PORTC = port_restore;
}

void buzzer_off (void)
{
 unsigned char port_restore = 0;
 port_restore = PINC;
 port_restore = port_restore & 0xF7;
 PORTC = port_restore;
}

void left_position_encoder_interrupt_init (void) //Interrupt 4 enable
{
 cli(); //Clears the global interrupt
 EICRB = EICRB | 0x02; // INT4 is set to trigger with falling edge
 EIMSK = EIMSK | 0x10; // Enable Interrupt INT4 for left position encoder
 sei();   // Enables the global interrupt 
}

void right_position_encoder_interrupt_init (void) //Interrupt 5 enable
{
 cli(); //Clears the global interrupt
 EICRB = EICRB | 0x08; // INT5 is set to trigger with falling edge
 EIMSK = EIMSK | 0x20; // Enable Interrupt INT5 for right position encoder
 sei();   // Enables the global interrupt 
}

//ISR for right position encoder
ISR(INT5_vect)  
{
 ShaftCountRight++;  //increment right shaft position count
}


//ISR for left position encoder
ISR(INT4_vect)
{
 ShaftCountLeft++;  //increment left shaft position count
}


// Timer 5 initialized in PWM mode for velocity control
// Prescale:256
// PWM 8bit fast, TOP=0x00FF
// Timer Frequency:225.000Hz
void timer5_init()
{
	TCCR5B = 0x00;	//Stop
	TCNT5H = 0xFF;	//Counter higher 8-bit value to which OCR5xH value is compared with
	TCNT5L = 0x01;	//Counter lower 8-bit value to which OCR5xH value is compared with
	OCR5AH = 0x00;	//Output compare register high value for Left Motor
	OCR5AL = 0xFF;	//Output compare register low value for Left Motor
	OCR5BH = 0x00;	//Output compare register high value for Right Motor
	OCR5BL = 0xFF;	//Output compare register low value for Right Motor
	OCR5CH = 0x00;	//Output compare register high value for Motor C1
	OCR5CL = 0xFF;	//Output compare register low value for Motor C1
	TCCR5A = 0xA9;	/*{COM5A1=1, COM5A0=0; COM5B1=1, COM5B0=0; COM5C1=1 COM5C0=0}
 					  For Overriding normal port functionality to OCRnA outputs.
				  	  {WGM51=0, WGM50=1} Along With WGM52 in TCCR5B for Selecting FAST PWM 8-bit Mode*/
	
	TCCR5B = 0x0B;	//WGM12=1; CS12=0, CS11=1, CS10=1 (Prescaler=64)
}

void adc_init()
{
	ADCSRA = 0x00;
	ADCSRB = 0x00;		//MUX5 = 0
	ADMUX = 0x20;		//Vref=5V external --- ADLAR=1 --- MUX4:0 = 0000
	ACSR = 0x80;
	ADCSRA = 0x86;		//ADEN=1 --- ADIE=1 --- ADPS2:0 = 1 1 0
}

//Function For ADC Conversion
unsigned char ADC_Conversion(unsigned char Ch) 
{
	unsigned char a;
	if(Ch>7)
	{
		ADCSRB = 0x08;
	}
	Ch = Ch & 0x07;  			
	ADMUX= 0x20| Ch;	   		
	ADCSRA = ADCSRA | 0x40;		//Set start conversion bit
	while((ADCSRA&0x10)==0);	//Wait for conversion to complete
	a=ADCH;
	ADCSRA = ADCSRA|0x10; //clear ADIF (ADC Interrupt Flag) by writing 1 to it
	ADCSRB = 0x00;
	return a;
}

//Function To Print Sesor Values At Desired Row And Coloumn Location on LCD
void print_sensor(char row, char coloumn,unsigned char channel)
{
	
	ADC_Value = ADC_Conversion(channel);
	lcd_print(row, coloumn, ADC_Value, 3);
}

unsigned int Sharp_GP2D12_estimation(unsigned char adc_reading)
{
	float distance;
	unsigned int distanceInt;
	distance = (int)(10.00*(2799.6*(1.00/(pow(adc_reading,1.1546)))));
	distanceInt = (int)distance;
	if(distanceInt>800)
	{
		distanceInt=800;
	}
	return distanceInt;
}

//Function for velocity control
void velocity (unsigned char left_motor, unsigned char right_motor)
{
	OCR5AL = (unsigned char)left_motor;
	OCR5BL = (unsigned char)right_motor;
}

//Function used for setting motor's direction
void motion_set (unsigned char Direction)
{
 unsigned char PortARestore = 0;

 Direction &= 0x0F; 		// removing upper nibbel for the protection
 PortARestore = PORTA; 		// reading the PORTA original status
 PortARestore &= 0xF0; 		// making lower direction nibbel to 0
 PortARestore |= Direction; // adding lower nibbel for forward command and restoring the PORTA status
 PORTA = PortARestore; 		// executing the command
}

void forward (void) //both wheels forward
{
  motion_set(0x06);
}

void left (void) //Left wheel backward, Right wheel forward
{
  motion_set(0x05);
}

void right (void) //Left wheel forward, Right wheel backward
{
  motion_set(0x0A);
}

void stop (void)
{
  motion_set(0x00);
}

void linear_distance_mm(unsigned int DistanceInMM)
{
 float ReqdShaftCount = 0;
 unsigned long int ReqdShaftCountInt = 0;

 ReqdShaftCount = DistanceInMM / 5.338; // division by resolution to get shaft count
 ReqdShaftCountInt = (unsigned long int) ReqdShaftCount;
  
 ShaftCountRight = 0;
 while(1)
 {
  if(ShaftCountRight > ReqdShaftCountInt)
  {
  	break;
  }
 } 
 stop(); //Stop robot
}

//Function used for turning robot by specified degrees
void angle_rotate(unsigned int Degrees)
{
 float ReqdShaftCount = 0;
 unsigned long int ReqdShaftCountInt = 0;

 ReqdShaftCount = (float) Degrees/ 4.090; // division by resolution to get shaft count
 ReqdShaftCountInt = (unsigned int) ReqdShaftCount;
 ShaftCountRight = 0; 
 ShaftCountLeft = 0; 

 while (1)
 {
  if((ShaftCountRight >= ReqdShaftCountInt) | (ShaftCountLeft >= ReqdShaftCountInt))
  break;
 }
 stop(); //Stop robot
}

void left_degrees(unsigned int Degrees) 
{
// 88 pulses for 360 degrees rotation 4.090 degrees per count
 left(); //Turn left
 velocity(150,150);
 angle_rotate(Degrees);
}

void right_degrees(unsigned int Degrees)
{
// 88 pulses for 360 degrees rotation 4.090 degrees per count
 right(); //Turn right
 velocity(150,150);
 angle_rotate(Degrees);
}

void forward_mm(unsigned int DistanceInMM)
{
 forward();
 velocity(146,150);
 linear_distance_mm(DistanceInMM);
}

void init_devices (void)
{
 	cli(); //Clears the global interrupts
	port_init();
	adc_init();
	timer5_init();
	left_position_encoder_interrupt_init();
	right_position_encoder_interrupt_init();

	sei();   //Enables the global interrupts
}

void line_follow(unsigned int z)
{
	while(n=z)
	{
		Left_white_line = ADC_Conversion(3);	//Getting data of Left WL Sensor
		Center_white_line = ADC_Conversion(2);	//Getting data of Center WL Sensor
		Right_white_line = ADC_Conversion(1);	//Getting data of Right WL Sensor

		flag=0;

		print_sensor(1,1,3);	//Prints value of White Line Sensor1
		print_sensor(1,5,2);	//Prints Value of White Line Sensor2
		print_sensor(1,9,1);	//Prints Value of White Line Sensor3
		
		sharp = ADC_Conversion(9);						//Stores the Analog value of front sharp connected to ADC channel 11 into variable "sharp"
		state_value = Sharp_GP2D12_estimation(sharp);				//Stores Distance calsulated in a variable "value".
		lcd_print(2,14,state_value,3); 						//Prints Value Of Distanc in MM measured by Sharp Sensor.
		
		sharp = ADC_Conversion(10);						//Stores the Analog value of front sharp connected to ADC channel 11 into variable "sharp"
		place_value = Sharp_GP2D12_estimation(sharp);				//Stores Distance calsulated in a variable "value".
		lcd_print(1,14,place_value,3);

		lcd_cursor(2,1);
		lcd_string("n=");
		lcd_print(2,5,n,2);
		
		if((Center_white_line>0x0a) && (flag==0))
		{
			flag=1;
			forward();
			velocity(175,180);
		}
		
		if(Center_white_line>0x73)
		{
		n=n+1;
		break;
		}
		
		if((Left_white_line>0x0a) && (flag==0))
		{
			flag=1;
			forward();
			velocity(126,150);
		}
		
		if((Right_white_line>0x0a) && (flag==0))
		{
			flag=1;
			forward();
			velocity(146,120);
		}

		if ((Center_white_line<0x0a) && (Right_white_line<0x0a) && (Left_white_line<0x0a))
		{
			stop();
		}

		if ((Center_white_line>0x0a) && (Right_white_line>0x0a) && (Left_white_line>0x0a))
		{
			stop();
		}
	}
}

void line_follow_park(unsigned int z)
{
	while(n=z)
	{
		flag=0;

		if((Center_white_line>0x0a) && (flag==0))
		{
			flag=1;
			forward();
			velocity(175,180);
		}
		
		if(Center_white_line>0x73)
		{
		n=n-1;
		break;
		}
		
		if((Left_white_line>0x0a) && (flag==0))
		{
			flag=1;
			forward();
			velocity(126,150);
		}
		
		if((Right_white_line>0x0a) && (flag==0))
		{
			flag=1;
			forward();
			velocity(146,120);
		}

		if ((Center_white_line<0x0a) && (Right_white_line<0x0a) && (Left_white_line<0x0a))
		{
			stop();
		}

		if ((Center_white_line>0x0a) && (Right_white_line>0x0a) && (Left_white_line>0x0a))
		{
			stop();
		}
	}
}

void buzz()
{	
	buzzer_on();
	_delay_ms(500);
	buzzer_off();
}

void sensor_read_place()
{
	if(place_value >70 && place_value <100)
	{
		p=p+1;
		a1=a1+1;
		R[a1]=p;
	}
	
	if(place_value >100 && place_value <120)
	{
		p=p+1;
		b1=b1+1;
		V[b1]=p;
	}
}
	
void sensor_read_state()
{
	if(place_value >70 && place_value <100)
	{
		a2=a2+1;
		O[a2]=p;
		buzz();
	}
	
	if(place_value >100)
	{
		b2=b2+1;
		A[b2]=p;
	}
}

void identifying_slots()
{
	for(l=1;l<=b2;l++)
	{
		for(j=1;j<=9;j++)
		{
			if (A[l]=R[j])
			{
				a=a+1;
				res_avi[a]=R[j];
			}
			
			else if(A[l]=V[j])
			{
				b=b+1;
				vis_avi[b]=V[j];
			}
		}
	}
}

void final_display()
{
	lcd_cursor(1,1);
	lcd_string("V_Avi:");
	
	for(l=7;l<=b;l++)
	{
		lcd_cursor(1,l);
		lcd_print(2,5,vis_avi[l],2);
	}
	
	lcd_cursor(2,1);
	lcd_string("R_Avi:");

	for(j=7;j<=a;j++)
	{
		lcd_cursor(2,j);
		lcd_print(2,5,res_avi[j],2);
	}
}

//*****************************************Main Function*************************************************//

int main()
{
		init_devices();
		lcd_set_4bit();
		lcd_init();
		n=0;

////////////////////////////////////////// Staring stage //////////////////////////////////////////////////
	
		_delay_ms(1500);	
		forward_mm(35);
		stop();

//1st stage************

line_follow(1);						

		forward_mm(42);
		stop();
		sensor_read_place();
		_delay_ms(500);
	
line_follow(2);

		forward_mm(43);
		stop();
		sensor_read_state();
		_delay_ms(500);

//2nd stage************

line_follow(3);

		forward_mm(41);
		stop();
		sensor_read_place();
		_delay_ms(500);

line_follow(4);

		forward_mm(43);
		stop();
		sensor_read_state();
		_delay_ms(500);
						
//3rd stage************

line_follow(5);

		forward_mm(42);
		stop();
		sensor_read_place();
		_delay_ms(500);

line_follow(6);

		forward_mm(43);
		stop();
		sensor_read_state();
		_delay_ms(500);

//////////////////////////////////////////// Turn stage //////////////////////////////////////////////////

line_follow(7);
	
		forward_mm(35);
		stop();
		_delay_ms(500);
		right_degrees(88);

//4th stage************
line_follow(8);

		forward_mm(41);
		stop();
		sensor_read_place();
		_delay_ms(500);

line_follow(9);

		forward_mm(43);
		stop();
		sensor_read_state();
		_delay_ms(500);

//5th stage************

line_follow(10);

		forward_mm(42);
		stop();
		sensor_read_place();
		_delay_ms(500);

line_follow(11);

		forward_mm(41);
		stop();
		sensor_read_state();
		_delay_ms(500);

//6th stage************

line_follow(12);
		
		forward_mm(43);
		stop();
		sensor_read_place();
		_delay_ms(500);

line_follow(13);

		forward_mm(41);
		stop();
		sensor_read_state();
		_delay_ms(500);

//////////////////////////////////////////// Turn stage //////////////////////////////////////////////////

line_follow(14);

		forward_mm(35);
		stop();
		_delay_ms(500);
		right_degrees(87);

//7th stage************

line_follow(15);

		forward_mm(42);
		stop();
		sensor_read_place();
		_delay_ms(500);

line_follow(16);

		forward_mm(41);
		stop();
		sensor_read_state();
		_delay_ms(500);

//8th stage************

line_follow(17);

		forward_mm(43);
		stop();
		sensor_read_place();
		_delay_ms(500);

line_follow(18);

		forward_mm(41);
		stop();
		sensor_read_state();
		_delay_ms(500);

//9th stage************

line_follow(19);

		forward_mm(42);
		stop();
		sensor_read_place();
		_delay_ms(500);

line_follow(20);

		forward_mm(43);
		stop();
		sensor_read_state();
		_delay_ms(500);

//////////////////////////////////////////// Ending stage //////////////////////////////////////////////////		
	
		forward_mm(170);			
		stop();
		_delay_ms(500);
		right_degrees(178);
		identifying_slots();
		final_display();

////////////////////////////////////////////// Parking /////////////////////////////////////////////////////

	if(res_avi[b]>=1 && res_avi[b]<=3)			// Parking between 1 to 3 slots ////////////////////////////
	{
		line_follow_park(14);
		
			forward_mm(35);
			stop();
			_delay_ms(500);
			left_degrees(90);
		
		line_follow_park(7);
		
			forward_mm(35);
			stop();
			_delay_ms(500);
			left_degrees(90);
	
		if(res_avi[b]=3)			// Parking in 3rd slot
		{
			line_follow_park(6);
				
				forward_mm(35);
				stop();
				_delay_ms(500);
				right_degrees(89);	//Parking turn
				stop();
				forward_mm(110);		//Parking
				stop();
			
		}

		if(res_avi[b]=2)			// Parking in 2nd slot
		{
			line_follow_park(4);
				
				forward_mm(35);
				stop();
				_delay_ms(500);
				right_degrees(89);	//Parking turn
				stop();
				forward_mm(110);		//Parking
				stop();
		}

		if(res_avi[b]=1)			// Parking in 1st slot
		{
			line_follow_park(2);
				
				forward_mm(35);
				stop();
				_delay_ms(500);
				right_degrees(89);	//Parking turn
				stop();
				forward_mm(110);		//Parking
				stop();
		}
	}

	if(res_avi[b]>=4 && res_avi[b]<=6)			// Parking between 4 to 6 slots ////////////////////////////
	{
		line_follow_park(14);
		
			forward_mm(35);
			stop();
			_delay_ms(500);
			left_degrees(90);

		if(res_avi[b]=6)			// Parking in 6th slot
		{
			line_follow_park(13);
				
				forward_mm(35);
				stop();
				_delay_ms(500);
				right_degrees(89);	//Parking turn
				stop();
				forward_mm(110);		//Parking
				stop();
		}

		if(res_avi[b]=5)			// Parking in 5th slot
		{
			line_follow_park(11);
				
				forward_mm(35);
				stop();
				_delay_ms(500);
				right_degrees(89);	//Parking turn
				stop();
				forward_mm(110);		//Parking
				stop();
		}
	
		if(res_avi[b]=4)			// Parking in 4th slot
		{
			line_follow_park(9);
				
				forward_mm(35);
				stop();
				_delay_ms(500);
				right_degrees(89);	//Parking turn
				stop();
				forward_mm(110);		//Parking
				stop();
		}
	}

	if(res_avi[b]>=7 && res_avi[b]<=9)			// Parking betwween 9 to 7 slots /////////////////////////////
	{
		if(res_avi[b]=9)			// Parking in 9th slot
		{
			line_follow_park(20);
				
				forward_mm(35);
				stop();
				_delay_ms(500);
				right_degrees(89);	//Parking turn
				stop();
				forward_mm(110);		//Parking
				stop();
		}

		if(res_avi[b]=8)			// Parking in 8th slot
		{
			line_follow_park(18);
				
				forward_mm(35);
				stop();
				_delay_ms(500);
				right_degrees(89);	//Parking turn
				stop();
				forward_mm(110);		//Parking
				stop();
		}

		if(res_avi[b]=7)			// Parking in 7th slot
		{
			line_follow_park(16);
				
				forward_mm(35);
				stop();
				_delay_ms(500);
				right_degrees(89);	//Parking turn
				stop();
				forward_mm(110);		//Parking
				stop();
		}
	}

//////////////////////////////////////////////////// The End //////////////////////////////////////////////////
}

//*****************************************End Main Function*************************************************//
