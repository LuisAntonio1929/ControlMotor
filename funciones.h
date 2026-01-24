/* 
 * File:   funciones.h
 * Author: Victus
 *
 * Created on 2 de diciembre de 2025, 11:21 AM
 */

#ifndef FUNCIONES_H
#define	FUNCIONES_H
//**********Funciones****************************
void configuracion(void);
void habilitarInterrupciones(int1 habilitar);
void limpiarPuertoSerie(void);
void imprimir(char *mensaje);
void imprimirC(char mensaje);
void TMR4_INT(void);
int16 leer_adc(int1 channel);
void controlarMotor(float accion, int1 truncado);
void setPWM(int1 dir, int16 dc);
void turnOffPWM(void);
void desplazarTabla(float *t,float nv,int n);
void desplazarTabla16(int16 *t,int16 nv,int n);
float productoPunto(float *t1,float *t2,int n);
void leerPuertoSerie(void);
void interrupcionExterna(void);
int es_flotante(char *s);
void ejecutarOrden(void);
void decisiones2(char *cadena, int modo);
void mensajeInicial(void);
void controlCascadaPosicion(void);
void control_P_Posicion(void);
void controlTodoNadaPosicion(void);
void control_PI_Velocidad(void);
void controlAbiertoVelocidad(void);
void controlTodoNadaVelocidad(void);
void controlar(void);
void calcularVelocidad(void);
void obtenerSetPoint(void);
void leerPotenciometros(void);
float calcularCaminoCorto(float pos, float setpoint0);
void inicializarPotenciometrosVirtuales(void);
void decisiones1(char *cadena, int i,int *modo);
void actualizarTablaVelocidad(void);

#endif