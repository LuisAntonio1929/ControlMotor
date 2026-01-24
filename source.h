/* 
 * File:   source.h
 * Author: Victus
 *
 * Created on November 20, 2025, 5:00 PM
 */

#include <16f1718.h>

#use delay(internal=8MHZ)
//#pin_select TX1 = PIN_C6
//#pin_select RX1 = PIN_C7
//#use rs232(baud=9600,parity=N,xmit=PIN_C6,rcv=PIN_C7,bits=8)
#FUSES INTRC_IO
#FUSES FCMEN // Permite seguir funcionando aunque falle el osc. externo
#FUSES IESO //Internal External Switch Over mode enabled
#FUSES NOCLKOUT   //Al ser HS el PIC ignora esta directiva
#FUSES NOBROWNOUT // Brownout dsactivado, no se reinica por caida de tensión
#FUSES NOPROTECT // No se protege el código
#FUSES NOLVP //para poder usar el PICkit
#FUSES NOWDT //No se usa el WDT
#FUSES NOPUT //No se usa el power-up timer
#FUSES MCLR //Se activa el master clear reset
#FUSES NOLPBOR
#FUSES NODEBUG
#FUSES STVREN

struct {
    unsigned int SCS : 2;
    int1 u;
    unsigned int IRCF : 4;
    int1 SPLLEN;
}OSCCON;
#byte OSCCON = 0x99
struct {
    int1 TRISC0;
    int1 TRISC1;
    int1 TRISC2;
    int1 TRISC3;
    int1 TRISC4;
    int1 TRISC5;
    int1 TRISC6;
    int1 TRISC7;
}TRISC;
#byte TRISC = 0x08E
struct {
    int1 LED1;
    int1 PORTC1;
    int1 PORTC2;
    int1 LED2;
    int1 LED3;
    int1 LED4;
    int1 PORTC6;
    int1 PORTC7;
}PORTC;
#byte PORTC = 0x00E
//#bit LED1 = PORTC.0
//#bit LED2 = PORTC.3
//#bit LED3 = PORTC.4
//#bit LED4 = PORTC.5
struct {
    int1 ANSC0;
    int1 ANSC1;
    int1 ANSC2;
    int1 ANSC3;
    int1 ANSC4;
    int1 ANSC5;
    int1 ANSC6;
    int1 ANSC7;
}ANSELC;
#byte ANSELC = 0x18E
struct {
    int1 ANSA0;
    int1 ANSA1;
    int1 ANSA2;
    int1 ANSA3;
    int1 ANSA4;
    int1 ANSA5;
    int1 ANSA6;
    int1 ANSA7;
}ANSELA;
#byte ANSELA = 0x18C
struct {
    int1 PORTA0;
    int1 PORTA1;
    int1 PORTA2;
    int1 PORTA3;
    int1 PORTA4;
    int1 PORTA5;
    int1 PORTA6;
    int1 PORTA7;
}PORTA;
#byte PORTA = 0x0C
struct {
    int1 TRISA0;
    int1 TRISA1;
    int1 TRISA2;
    int1 TRISA3;
    int1 TRISA4;
    int1 TRISA5;
    int1 TRISA6;
    int1 TRISA7;
}TRISA;
#byte TRISA = 0x8C
struct {
    int1 PORTE0;
    int1 PORTE1;
    int1 PORTE2;
    int1 PORTE3;
    int1 PORTE4;
    int1 PORTE5;
    int1 PORTE6;
    int1 PORTE7;
}PORTE;
#byte PORTE = 0x10
struct {
    int1 TRISE0;
    int1 TRISE1;
    int1 TRISE2;
    int1 TRISE3;
    int1 TRISE4;
    int1 TRISE5;
    int1 TRISE6;
    int1 TRISE7;
}TRISE;
#byte TRISE = 0x90
struct {
    int1 TRISB0;
    int1 TRISB1;
    int1 TRISB2;
    int1 TRISB3;
    int1 TRISB4;
    int1 TRISB5;
    int1 TRISB6;
    int1 TRISB7;
}TRISB;
#byte TRISB = 0x8D
struct {
    int1 PORTB0;
    int1 PORTB1;
    int1 PORTB2;
    int1 PORTB3;
    int1 PORTB4;
    int1 PORTB5;
    int1 PORTB6;
    int1 PORTB7;
}PORTB;
#byte PORTB = 0x0D
//ADC y PWM
struct {
    int PS : 3;
    int1 PSA;
    int1 TMR0SE;
    int1 TMR0CS;
    int1 INTEDG;
    int1 nWPUEN;
}OPTION_REG;
#byte OPTION_REG = 0x095
struct {
    int1 IOCIF;
    int1 INTF;
    int1 TMR0IF;
    int1 IOCIE;
    int1 INTE;
    int1 TMR0IE;
    int1 PEIE;
    int1 GIE;
}INTCON;
#byte INTCON = 0x0B
#byte TMR0 = 0x15
#byte T0CKIPPS = 0xE11
struct {
    int TMR2;
    int PR2;
    struct {
        unsigned int T2CKPS : 2;
        int1 TMR2ON;
        unsigned int T2OUTPS : 4;
        int1 u;
    }T2CON;
}TMR2REG;
#byte TMR2REG = 0x01A
#byte TMR2 = 0x01A
#byte PR2 = 0x01B
#byte T2CON = 0x01C
struct {
    int TMR4;
    int PR4;
    struct {
        unsigned int T4CKPS : 2;
        int1 TMR4ON;
        unsigned int T4OUTPS : 4;
        int1 u;
    }T4CON;
}TMR4REG;
#byte TMR4REG = 0x415
#byte TMR4 = 0x415
#byte PR4 = 0x416
#byte T4CON = 0x417
struct {
    int16 ADRES;
    struct {
        int1 ADON;
        int1 GOnDone;
        unsigned int CHS : 5;
        int1 u;
    }ADCON0;
    struct {
        unsigned int ADPREF : 2;
        int1 ADNREF;
        int1 u;
        unsigned int ADCS : 3;
        int1 ADFM;
    }ADCON1;
    struct {
        unsigned int u : 4;
        unsigned int TRIGSEL : 4;
    }ADCON2;
}ADCREG;
#byte ADCREG = 0x09B
#byte ADRESL = 0x09B
#byte ADRESH = 0x09C
#byte ADCON0 = 0x9D
#byte ADCON1 = 0x9E
#byte ADCON2 = 0x9F
struct{
    unsigned int16 TMR1;
    struct{
        int1 TMR1ON;
        int1 u;
        int1 nT1SYNC;
        int1 T1OSCEN;
        int T1CKPS : 2;
        int TMR1CS : 2;
    }T1CON;
    struct{
        int T1GSS : 2;
        int1 T1GVAL;
        int1 T1GGOnDONE;
        int1 T1GSPM;
        int1 T1GTM;
        int1 T1GPOL;
        int1 TMR1GE;
    }T1GCON;
}TMR1REG;
#byte TMR1REG = 0x16;
#byte TMR1L = 0x16;
#byte TMR1H = 0x17;
#byte T1CON = 0x18;
#byte T1GCON = 0x19;
struct {
    struct {
        int1 TMR1IF;
        int1 TMR2IF;
        int1 CCP1IF;
        int1 SSP1IF;
        int1 TXIF;
        int1 RCIF;
        int1 ADIF;
        int1 TMR1GIF;
    }PIR1;
    struct {
        int1 CCP2IF;
        int1 TMR4IF;
        int1 TMR6IF;
        int1 BCL1IF;
        int1 u;
        int1 C1IF;
        int1 C2IF;
        int1 OSFIF;
    }PIR2;
}PIR;
#byte PIR = 0x011
#byte PIR1 = 0x011
#byte PIR2 = 0x012
struct {
    struct {
        int1 TMR1IE;
        int1 TMR2IE;
        int1 CCP1IE;
        int1 SSP1IE;
        int1 TXIE;
        int1 RCIE;
        int1 ADIE;
        int1 TMR1GIE;
    }PIE1;
    struct {
        int1 CCP2IE;
        int1 TMR4IE;
        int1 TMR6IE;
        int1 BCL1IE;
        int1 u;
        int1 C1IE;
        int1 C2IE;
        int1 OSFIE;
    }PIE2;
}PIE;
#byte PIE = 0x91
#byte PIE1 = 0x91
#byte PIE2 = 0x92
struct {
    unsigned int C1TSEL : 2;
    unsigned int C2TSEL : 2;
    unsigned int C3TSEL : 2;
    unsigned int C4TSEL : 2;
}CCPTMRS;
#byte CCPTMRS = 0x29E

#byte RC1PPS = 0xEA1
#byte RC2PPS = 0xEA2
struct{
    struct{
        unsigned int u : 6;
        unsigned int PWM3DCL : 2;
        unsigned int PWM3DCH;
        struct{
            unsigned int u1 : 4;
            int1 PWM3POL;
            int1 PWM3OUT;
            int1 u2;
            int1 PWM3EN;
        }PWM3CON;
    }PWM3;
    struct{
        unsigned int u : 6;
        unsigned int PWM4DCL : 2;
        unsigned int PWM4DCH;
        struct{
            unsigned int u1 : 4;
            int1 PWM4POL;
            int1 PWM4OUT;
            int1 u2;
            int1 PWM4EN;
        }PWM4CON;
    }PWM4;
}PWMREG;
#byte PWMREG = 0x617
#byte PWM3DCL = 0x617
#byte PWM3DCH = 0x618
#byte PWM3CON = 0x619
#byte PWM4DCL = 0x61A
#byte PWM4DCH = 0x61B
#byte PWM4CON = 0x61C

//USART
#byte RXPPS = 0xE24     //Periferal input selection RX
#byte RC6PPS = 0xEA6	//Periferal output selection RC6
struct{
    unsigned int RC1REG;
    unsigned int TX1REG;
    int16 SP1BRG;
    struct{
        int1 RX9D;
        int1 OERR;
        int1 FERR;
        int1 ADDEN;
        int1 CREN;
        int1 SREN;
        int1 RX9;
        int1 SPEN;
    }RC1STA;
    struct{
        int1 TX9D;
        int1 TRMT;
        int1 BRGH;
        int1 SENDB;
        int1 SYNC;
        int1 TXEN;
        int1 TX9;
        int1 CSRC;
    }TX1STA;
    struct{
        int1 ABDEN;
        int1 WUE;
        int1 u1;
        int1 BRG16;
        int1 SCKP;
        int1 u2;
        int1 RCIDL;
        int1 ABDOVF;
    }BAUD1CON;
}EUSART;
#byte EUSART = 0x199
#byte RC1REG = 0x199
#byte TX1REG = 0x19A	//
#byte SP1BRGL = 0x19B	//
#byte SP1BRGH = 0x19C	//
#byte RC1STA = 0x19D
#byte TX1STA = 0x19E	//
#byte BAUD1CON = 0x19F	//

#byte WPUC = 0x20E
//CLC1
#byte CLCIN0PPS = 0xE28
#byte CLCIN2PPS = 0xE2A
#byte RA2PPS = 0xE92
//CLC2
struct{
    struct{
        int1 MLC1OUT;
        int1 MLC2OUT;
        int1 MLC3OUT;
        int1 MLC4OUT;
        unsigned int u : 4;
    }CLCDATA;
    struct{
        struct{
            unsigned int LC1MODE : 3;
            int1 LC1INTN;
            int1 LC1INTP;
            int1 LC1OUT;
            int1 u;
            int1 LC1EN;
        }CLC1CON;
        struct{
            int1 LC1G1POL;
            int1 LC1G2POL;
            int1 LC1G3POL;
            int1 LC1G4POL;
            unsigned int u : 3;
            int1 LC1POL;
        }CLC1POL;
        unsigned int CLC1SEL0;
        unsigned int CLC1SEL1;
        unsigned int CLC1SEL2;
        unsigned int CLC1SEL3;
        struct{
            int1 LC1G1D1N;
            int1 LC1G1D1T;
            int1 LC1G1D2N;
            int1 LC1G1D2T;
            int1 LC1G1D3N;
            int1 LC1G1D3T;
            int1 LC1G1D4N;
            int1 LC1G1D4T;
        }CLC1GLS0;
        struct{
            int1 LC1G2D1N;
            int1 LC1G2D1T;
            int1 LC1G2D2N;
            int1 LC1G2D2T;
            int1 LC1G2D3N;
            int1 LC1G2D3T;
            int1 LC1G2D4N;
            int1 LC1G2D4T;
        }CLC1GLS1;
        struct{
            int1 LC1G3D1N;
            int1 LC1G3D1T;
            int1 LC1G3D2N;
            int1 LC1G3D2T;
            int1 LC1G3D3N;
            int1 LC1G3D3T;
            int1 LC1G3D4N;
            int1 LC1G3D4T;
        }CLC1GLS2;
        struct{
            int1 LC1G4D1N;
            int1 LC1G4D1T;
            int1 LC1G4D2N;
            int1 LC1G4D2T;
            int1 LC1G4D3N;
            int1 LC1G4D3T;
            int1 LC1G4D4N;
            int1 LC1G4D4T;
        }CLC1GLS3;
    }CLC1;
    struct{
        struct{
            unsigned int LC2MODE : 3;
            int1 LC2INTN;
            int1 LC2INTP;
            int1 LC2OUT;
            int1 u;
            int1 LC2EN;
        }CLC2CON;
        struct{
            int1 LC2G1POL;
            int1 LC2G2POL;
            int1 LC2G3POL;
            int1 LC2G4POL;
            unsigned int u : 3;
            int1 LC2POL;
        }CLC2POL;
        unsigned int CLC2SEL0;
        unsigned int CLC2SEL1;
        unsigned int CLC2SEL2;
        unsigned int CLC2SEL3;
        struct{
            int1 LC2G1D1N;
            int1 LC2G1D1T;
            int1 LC2G1D2N;
            int1 LC2G1D2T;
            int1 LC2G1D3N;
            int1 LC2G1D3T;
            int1 LC2G1D4N;
            int1 LC2G1D4T;
        }CLC2GLS0;
        struct{
            int1 LC2G2D1N;
            int1 LC2G2D1T;
            int1 LC2G2D2N;
            int1 LC2G2D2T;
            int1 LC2G2D3N;
            int1 LC2G2D3T;
            int1 LC2G2D4N;
            int1 LC2G2D4T;
        }CLC2GLS1;
        struct{
            int1 LC2G3D1N;
            int1 LC2G3D1T;
            int1 LC2G3D2N;
            int1 LC2G3D2T;
            int1 LC2G3D3N;
            int1 LC2G3D3T;
            int1 LC2G3D4N;
            int1 LC2G3D4T;
        }CLC2GLS2;
        struct{
            int1 LC2G4D1N;
            int1 LC2G4D1T;
            int1 LC2G4D2N;
            int1 LC2G4D2T;
            int1 LC2G4D3N;
            int1 LC2G4D3T;
            int1 LC2G4D4N;
            int1 LC2G4D4T;
        }CLC2GLS3;
    }CLC2;
    struct{
        struct{
            unsigned int LC3MODE : 3;
            int1 LC3INTN;
            int1 LC3INTP;
            int1 LC3OUT;
            int1 u;
            int1 LC3EN;
        }CLC3CON;
        struct{
            int1 LC3G1POL;
            int1 LC3G2POL;
            int1 LC3G3POL;
            int1 LC3G4POL;
            unsigned int u : 3;
            int1 LC3POL;
        }CLC3POL;
        unsigned int CLC3SEL0;
        unsigned int CLC3SEL1;
        unsigned int CLC3SEL2;
        unsigned int CLC3SEL3;
        struct{
            int1 LC3G1D1N;
            int1 LC3G1D1T;
            int1 LC3G1D2N;
            int1 LC3G1D2T;
            int1 LC3G1D3N;
            int1 LC3G1D3T;
            int1 LC3G1D4N;
            int1 LC3G1D4T;
        }CLC3GLS0;
        struct{
            int1 LC3G2D1N;
            int1 LC3G2D1T;
            int1 LC3G2D2N;
            int1 LC3G2D2T;
            int1 LC3G2D3N;
            int1 LC3G2D3T;
            int1 LC3G2D4N;
            int1 LC3G2D4T;
        }CLC3GLS1;
        struct{
            int1 LC3G3D1N;
            int1 LC3G3D1T;
            int1 LC3G3D2N;
            int1 LC3G3D2T;
            int1 LC3G3D3N;
            int1 LC3G3D3T;
            int1 LC3G3D4N;
            int1 LC3G3D4T;
        }CLC3GLS2;
        struct{
            int1 LC3G4D1N;
            int1 LC3G4D1T;
            int1 LC3G4D2N;
            int1 LC3G4D2T;
            int1 LC3G4D3N;
            int1 LC3G4D3T;
            int1 LC3G4D4N;
            int1 LC3G4D4T;
        }CLC3GLS3;
    }CLC3;
    struct{
        struct{
            unsigned int LC4MODE : 3;
            int1 LC4INTN;
            int1 LC4INTP;
            int1 LC4OUT;
            int1 u;
            int1 LC4EN;
        }CLC4CON;
        struct{
            int1 LC4G1POL;
            int1 LC4G2POL;
            int1 LC4G3POL;
            int1 LC4G4POL;
            unsigned int u : 3;
            int1 LC4POL;
        }CLC4POL;
        unsigned int CLC4SEL0;
        unsigned int CLC4SEL1;
        unsigned int CLC4SEL2;
        unsigned int CLC4SEL3;
        struct{
            int1 LC4G1D1N;
            int1 LC4G1D1T;
            int1 LC4G1D2N;
            int1 LC4G1D2T;
            int1 LC4G1D3N;
            int1 LC4G1D3T;
            int1 LC4G1D4N;
            int1 LC4G1D4T;
        }CLC4GLS0;
        struct{
            int1 LC4G2D1N;
            int1 LC4G2D1T;
            int1 LC4G2D2N;
            int1 LC4G2D2T;
            int1 LC4G2D3N;
            int1 LC4G2D3T;
            int1 LC4G2D4N;
            int1 LC4G2D4T;
        }CLC4GLS1;
        struct{
            int1 LC4G3D1N;
            int1 LC4G3D1T;
            int1 LC4G3D2N;
            int1 LC4G3D2T;
            int1 LC4G3D3N;
            int1 LC4G3D3T;
            int1 LC4G3D4N;
            int1 LC4G3D4T;
        }CLC4GLS2;
        struct{
            int1 LC4G4D1N;
            int1 LC4G4D1T;
            int1 LC4G4D2N;
            int1 LC4G4D2T;
            int1 LC4G4D3N;
            int1 LC4G4D3T;
            int1 LC4G4D4N;
            int1 LC4G4D4T;
        }CLC4GLS3;
    }CLC4;
}CLC;
#byte CLC = 0xF0F
#byte CLCDATA = 0xF0F
//CLC1
#byte CLC1CON = 0xF10
#byte CLC1POL = 0xF11
#byte CLC1SEL0 = 0xF12
#byte CLC1SEL1 = 0xF13
#byte CLC1SEL2 = 0xF14
#byte CLC1SEL3 = 0xF15
#byte CLC1GLS0 = 0xF16
#byte CLC1GLS1 = 0xF17
#byte CLC1GLS2 = 0xF18
#byte CLC1GLS3 = 0xF19
//CLC2
#byte CLC2CON = 0xF1A
#byte CLC2POL = 0xF1B
#byte CLC2SEL0 = 0xF1C
#byte CLC2SEL1 = 0xF1D
#byte CLC2SEL2 = 0xF1E
#byte CLC2SEL3 = 0xF1F
#byte CLC2GLS0 = 0xF20
#byte CLC2GLS1 = 0xF21
#byte CLC2GLS2 = 0xF22
#byte CLC2GLS3 = 0xF23
//CLC3
#byte CLC3CON = 0xF24
#byte CLC3POL = 0xF25
#byte CLC3SEL0 = 0xF26
#byte CLC3SEL1 = 0xF27
#byte CLC3SEL2 = 0xF28
#byte CLC3SEL3 = 0xF29
#byte CLC3GLS0 = 0xF2A
#byte CLC3GLS1 = 0xF2B
#byte CLC3GLS2 = 0xF2C
#byte CLC3GLS3 = 0xF2D
//CLC4
#byte CLC4CON = 0xF2E
#byte CLC4POL = 0xF2F
#byte CLC4SEL0 = 0xF30
#byte CLC4SEL1 = 0xF31
#byte CLC4SEL2 = 0xF32
#byte CLC4SEL3 = 0xF33
#byte CLC4GLS0 = 0xF34
#byte CLC4GLS1 = 0xF35
#byte CLC4GLS2 = 0xF36
#byte CLC4GLS3 = 0xF37

//Numerical controlled oscillator
/*
#byte NCO1ACCL = 0x498
#byte NCO1ACCH = 0x499
#byte NCO1ACCU = 0x49A
#byte NCO1INCL = 0x49B
#byte NCO1INCH = 0x49C
#byte NCO1INCU = 0x49D
#byte NCO1CON = 0x09E
#byte NCO1CLK = 0x49F
*/
/*
struct {
    int1 IOCAP0;
    int1 IOCAP1;
    int1 IOCAP2;
    int1 IOCAP3;
    int1 IOCAP4;
    int1 IOCAP5;
    int1 IOCAP6;
    int1 IOCAP7;
}IOCAP;
#byte IOCAP = 0x391
struct {
    int1 IOCAN0;
    int1 IOCAN1;
    int1 IOCAN2;
    int1 IOCAN3;
    int1 IOCAN4;
    int1 IOCAN5;
    int1 IOCAN6;
    int1 IOCAN7;
}IOCAN;
#byte IOCAN = 0x392
struct {
    int1 IOCAF0;
    int1 IOCAF1;
    int1 IOCAF2;
    int1 IOCAF3;
    int1 IOCAF4;
    int1 IOCAF5;
    int1 IOCAF6;
    int1 IOCAF7;
}IOCAF;
#byte IOCAF = 0x393
*/
/*
#bit RB0 = PORTB.0
struct {
    int1 IOCBP0;
    int1 IOCBP1;
    int1 IOCBP2;
    int1 IOCBP3;
    int1 IOCBP4;
    int1 IOCBP5;
    int1 IOCBP6;
    int1 IOCBP7;
}IOCBP;
#byte IOCBP = 0x394
struct {
    int1 IOCBN0;
    int1 IOCBN1;
    int1 IOCBN2;
    int1 IOCBN3;
    int1 IOCBN4;
    int1 IOCBN5;
    int1 IOCBN6;
    int1 IOCBN7;
}IOCBN;
#byte IOCBN = 0x395
*/
/*
#byte TMR6 = 0x41C
#byte PR6 = 0x41D
struct {
    int T6CKPS : 2;
    int1 TMR6ON;
    int T6OUTPS : 4;
    int1 u;
}T6CON;
#byte T6CON = 0x41E

#byte CCPR1L = 0x291
#byte CCPR1H = 0x292
#byte CCP1CON = 0x293

#byte CCPR2L = 0x298
#byte CCPR2H = 0x299
#byte CCP2CON = 0x29A
*/