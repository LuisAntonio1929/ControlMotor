/* 
 * File:   main.c
 * Autores: Luis Antonio Orbegoso Moreno, Pedro González Mariño, Maritza Elizabeth Albán Escobar
 *
 * Created on November 20, 2025, 5:00 PM
 */

#include "source.h"
#include "funciones.h"

#define LCD_ENABLE_PIN  PIN_A5                                    ////
#define LCD_RS_PIN      PIN_A6                                    ////
#define LCD_RW_PIN      PIN_A7                                    ////
#define LCD_DATA4       PIN_B4                                    ////
#define LCD_DATA5       PIN_B3                                    ////
#define LCD_DATA6       PIN_B2                                    ////
#define LCD_DATA7       PIN_B1 

#include <lcd.c>
#include <string.h>
#include <stdlib.h>
//**********Enumeraciones***************************
enum modoControl {modoOff,              //Control apagado
modoVoltPot,
modoVoltCmd,
modoPosPot,                             //Variable de control es la posición y la referencia es por potenciometro
modoVelPot,                             //Variable de control es la velocidad y la referencia es por potenciometro
modoPosCmd,                             //Variable de control es la posición y la referencia es por comando serial
modoVelCmd};                            //Variable de control es la velocidad y la referencia es por comando serial

enum modoDatos {normal,                 //La comunicación es con una persona
matlab};                                //La comunicación es con matlab

enum editar {NO_EDIT,                   //No se edita variable alguna
EDIT_DC,                                //Se va a editar el DutyCycle del control todo-o-nada
EDIT_KP_VEL,                            //Se va a editar la ganancia proporcional del control PI de velocidad
EDIT_KI_VEL,                            //Se va a editar la ganancia integral del control PI de velocidad
EDIT_KP_POS};                           //Se va a editar la ganancia proporcional del control proporcional de posición

enum tipoControl {NO_SELECTED,          //Tipo de control no seleccionado
CASCADA,                                //Control tipo cascada seleccionado
C_P,                                    //Control tipo proporcional seleccionado
C_PI,                                   //Control tipo proporcional integral seleccionado
TODONADA,                               //Control tipo todo o nada seleccionado
LAZOABIERTO};                           //Control de lazo abierto seleccionado
//Enumeraciones
modoControl modoActual = modoOff;           //Indica el modo de control actual del sistema
modoDatos modoEnvio = normal;               //Indica si la comunicación es con el usuario (normal) o con Matlab
editar variable = NO_EDIT;                  //Indica si se va a editar alguna variable
tipoControl tipoC = NO_SELECTED;            //Indica el tipo de lazo de control
//*************Estructuras***********************
typedef struct{
    int1 zonaMuerta;                        //Indica si se enceuntra en la zona muerta del potenciometro (1) o no (0) 
    int contCoindicencias;                  //Cuenta las veces en donde la diferencia de las lecturas no supera el humbral pre-definido
    int16 tabla[2];                         //Almacena el valor de las lecturas del potenciometro
    int16 lecturaIn;                        //Valor ADC del potenciometro
    int16 lecturaOut;                       //Lectura del potenciometro a mostrar
}potenciometro;

potenciometro potPerilla,                   //Potenciometro virtual de la perilla
        potEngranaje;                       //Potenciometro virtual del engranaje
//***********Definiciones************************
#define UMBRAL_ZONA_MUERTA        100        // Diferencia mínima entre lecturas analógicas para salir de la zona muerta
#define PCT_TO_DUTY               4.08f      // Factor de conversión de porcentaje a duty cycle
#define DUTY_MIN_ARRANQUE         20.0f      // Duty mínimo (en %) para vencer la inercia del motor
#define VEL_MAX_MOTOR_RPM         14000.0f   // Velocidad máxima del motor (rpm)
#define VEL_MAX_ENGRANAJE_RPM     150.0f     // Velocidad máxima del eje con engranaje (rpm)
#define ANGULO_MAX_GRADOS         180.0f     // Ángulo máximo permitido (grados)
#define VOLT_MAX                   12.0f     // Voltaje máximo del sistema
#define DELAY_MAX_MS              60000.0f   // Retardo máximo permitido (ms)
#define TRUNCAR_PCT                0.8f      // Factor de truncamiento aplicado a porcentajes
#define ERROR_MIN_POS              2.0f      // Error mínimo de posición permisible
#define ERROR_MIN_VEL            250.0f      // Error mínimo de velocidad permisible en lazo cerrado
#define DUTY_MAX                    408      // DutyCycle máximo a nivel de bytes
#define PCT_DUTY_TRUNCADO_MAX      80.0f     // Porcentaje de DutyCycle máximo truncado
//***********Variables****************************
float cmdSetPoint = 0.0,                    //Referencia introducida por terminal serial (puede estar en RPM o deg)
    refPos = 0.0,                           //Referencia de posición para el sistema (0° - 360°), sirve como variable intermedia para el calculo del camino más corto
    refPosOut = 0.0,                        //Referencia de la posición a mostrar para el usuario (-180° - 180°)
    posicion = 0.0,                         //Posición del eje del engranaje (0° - 360°)
    errPos = 0.0,                           //Error de posición en deg
    refPosInner = 0.0,                      //Referencia de posición real del sistema (-360° - 360°)
    velocidad = 0.0,                        //Velocidad del eje del motor en RPM
    refVel = 0.0,                           //Referencia de velocidad en el eje del motor en RPM
    errVel = 0.0,                           //Error de velocidad en el eje del motor en RPM
    Kp = 37.965,                            //Ganancia proporcional del lazo de posición en el control cascada de la posición en RPM/deg
    Kpp = 2.7,                             //Ganancia proporcional en el control proporcional de la posición
    refVelOut = 0.0,                        //Velocidad de referencia en el eje del engranaje en RPM
    velocidadOut = 0.0,                     //Velocidad del eje del engranaje en RPM
    u_motor = 0.0,                          //Acción de control del motor en DutyCycle (%)
    posOut = 0.0,                           //Posición del eje el engranaje a mostrarse por la LCD o serialmente en deg
    a = -1.0,                               //Constante que multiplica a la acción de control para el control digital
    DCposOut = 37.5,                        //DutyCycle para mostrar del controlador todo-o-nada de posición
    DCpos = 30.0,                           //DutyCycle del controlador todo-o-nada de posición
    DCvelOut = 100.0,                       //DutyCycle para mostrar del controlador todo-o-nada de velocidad
    DCvel = 80.0,                           //DutyCycle del controlador todo-o-nada de posición
    voltaje = 0.0,                          //Voltaje de entrada
    tabla_b[2]={0.00442, -0.002085},        //Ganancias discretas del control PI
    tabla_error_vel[2]={0.0, 0.0},          //Tabla de errores de velocidad
    tabla_KPI_continuo[2]={0.00442, 0.1168};//Ganancias continuas del control PI (índice 0: Kp, índice 1: Ki)

unsigned int16 tiempo = 0,                  //Tiempo de ejecución en bits
        tiempoDelay = 0,
        tabla_tiempo[2]={0, 0};             //Tabla de tiempos de ejecución (índice 0: tiempo mínimo, índice 1: tiempo máximo)

int1 update = 0,                            //Indica si hubo una actualización en las variables de control (potenciometros o accion de control)
    pausarConDelay=0,
    sentido = 0,                            //Indica el sentido de giro del motor (0: antihorario, 1: horario) desde la perspectiva del usuario
    actualizacionModo = 0,                  //Indica si se ha actualizado algún modo de control ya sea en la modalidad, tipo o cambio de ganancias
    mostrarInfo = 0,                        //Indica si se va a mostar información serialmente
    activado = 0,                           //Indica si se ha activado la acción de control
    caminoCorto = 0;                        //Indica se está activado el camino corto para el control de posición

char msj2[50],                              //Array de caracteres recogidos de la terminal serial
        leer;                               //Caracter leido de la terminal serial

unsigned int estado = 0,                    //
        npulsos = 0,                        //Número de pulsos contados en un tiempo de 20ms
        indexCadena = 0;                    //Índice de la cadena de caracteres leidos serialmente

//Constantes
const float ADC2deg = 360.0/1023.0,         //Convierte un valor ADC de 10bits a grados (0°-360°)
        TMR2RPM = 60.0*1000.0/(12.0*20.096),//Convierte el número de pulsos contador a RPM
        ADC2RPM = 28000.0/1023.0,           //Convierte un valor ADC de 10bits a RPM (0-28000)
        ENG2MOT = 96.125,                   //Convierte una velocidad angular en el eje del engranaje al eje del motor
        MOT2ENG = 1.0/96.125,               //Convierte una velocidad angular en el eje del motor al eje del engranaje
        TMR2MS = 0.001,                     //Convierte las lecturas del TMR1 a cantidades en ms
        RPM2DC = 1.0/176.164,               //Convierte velocidades en RPM a su correspondiente en DutyCycle para el control de velocidad en lazo abierto
        ADC2VOLT = 24.0/1023.0,             //Convierte un valor ADC de 10 bits a voltaje (0-24)
        VOLT2DC = 100.0/12.0,               //Convierte voltaje a porcentaje de DutyCycle
        Ts = 20.096/1000.0;                 //Tiempo de muestreo

//Comandos
char com1[]="POS",                          //Posición como variable de control
    com2[]="VEL",                           //Velocidad como variable de control
    com3[]="POT",                           //Lectura del potenciometro como setpoint
    com4[]="OFF",                           //Modo apagado
    com5[]="NORM",                          //Modo comunicación con el usuario
    com6[]="MATL",                          //Modo comunicación con Matlab
    com8[]="KP_VEL",                        //Para acceder a la ganacia proporcional del control PI de la velocidad
    com9[]="KI_VEL",                        //Para acceder a la ganancia integral del control PI de la velocidad
    com10[]="KP_POS",                       //Para acceder a la ganancia proporcional del control de posición
    com11[]="INFO",                         //Para solicitar información
    com12[]="PARAMS",                        //Para mostrar el valor de las ganancias
    com13[]="ON",                           //Para activar la acción de control
    com14[]="OPTIONS",                      //Para mostrar las opciones de lazos de control disponibles
    com15[]="CASCADE",                      //Tipo de lazo de control en cascada
    com16[]="P",                            //Tipo de lazo de control proporcional
    com17[]="PI",                           //Tipo de lazo de control PI
    com18[]="TN",                           //Control Todo o Nada
    com19[]="LA",                           //Control en Lazo Abierto
    com20[]="HELP",                         //Para mostrar instrucciones de comandos
    com21[]="SPATH",                        //Para activar el camino corto
    com22[]="NSPATH",                       //Para desactivar el camino corto
    com23[]="PAUSE",                        //Para pausar la acción de control
    com24[]="DC",                           //Para acceder al DutyCycle del controlador todo-o-nada
    com25[]="VOLT";                         //Voltaje como señal de control


/******************INTERRUPCIONES*******************************/


/***************************************************************
 * ISR: TMR4_INT (cada 20 ms). Lee pulsos (TMR0), actualiza
 * potenciómetros, calcula posición y velocidad, obtiene el
 * setpoint y ejecuta el control si está activado. Mide el
 * tiempo de ejecución usando TMR1.
 * Globales: npulsos, potEngranaje, posicion, velocidad,
 * refPos/refVel, activado, tiempo, update.
 * Llama: leerPotenciometros(), calcularVelocidad(),
 * obtenerSetPoint(), controlar().
 ***************************************************************/
#INT_TIMER4
void TMR4_INT(void){
    TMR1REG.T1CON.TMR1ON = 1;           //Inicia la cuenta del TMR1
    npulsos = TMR0;                     //Leer el número de pulsos contados
    TMR0 = 0;                           //Reiniciar TMR0
    leerPotenciometros();               //Se leen los valores de los potenciometros detectando la zona muerta
    posicion = potEngranaje.lecturaOut*ADC2deg;//Se calcula la posición del eje del engranaje
    calcularVelocidad();                //Se calcula la velocidad
    obtenerSetPoint();                  //Se calcula el setpoint
    if(activado){                       //Si está activado el control, se aplica la acción de control
        controlar();                    //Se lama a la acción de control
    }else{
        controlarMotor(0,0);
    }
    TMR1REG.T1CON.TMR1ON = 0;           //Termina la cuenta del TMR1
    tiempo = TMR1REG.TMR1;              //Se almacena el valor contado del TMR1
    TMR1REG.TMR1 = 0;                   //Se resetea el TMR1
    update = 1;
}

/***************************************************************
 * ISR: interrupcionExterna. Se ejecuta al presionar RB0.
 * Aplica un retardo antirrebotes, cierra la cadena recibida
 * por la terminal serial y activa el flag de actualización
 * de modo cuando el botón está en nivel bajo.
 * Globales: msj2[], indexCadena, actualizacionModo.
 * Llama: delay_ms().
 ***************************************************************/
#INT_EXT
void interrupcionExterna(void){
    delay_ms(20);                           //Filtro antirebotes
    if(PORTB.PORTB0==0){
        msj2[indexCadena] = '\0';           //Se añade el 0 en el indice de la cadena hasta donde se haya llegado
        actualizacionModo = 1;              //Se activa el flag de que un modo ha sido actualizado
    }
}

/***************************************************************
 * ISR: leerPuertoSerie. Lee un carácter recibido por UART y
 * actualiza la cadena del comando. Gestiona Backspace, detecta
 * retorno de carro para cerrar la cadena y activar el flag de
 * actualización, o almacena el carácter si no se supera el
 * límite de 50 bytes.
 * Globales: leer, msj2[], indexCadena, actualizacionModo.
 * Llama: ninguna.
 ***************************************************************/
#INT_RDA
void leerPuertoSerie(void){
    leer = EUSART.RC1REG;                      //Lectura del carácter recibido
    if((leer == 0x08)&&(indexCadena>0)){            //Si hay orden de Backspace (BS) y hay caracteres escritos se retrosede en la posicion de la cadena
        indexCadena--;
    }else if(leer == '\r'){                         //El retorno de carro desencadena el procesamiento del comando introducido
        msj2[indexCadena] = '\0';                   //Se añade el 0 en el indice de la cadena hasta donde se haya llegado
        actualizacionModo = 1;                      //Se activa el flag de que un modo ha sido actualizado
    }else if(indexCadena<50){               //Caso contrario si el indice aún no supera el límite establecido de 50 caracteres
        msj2[indexCadena] = leer;           //Se acarrera el caracter leido a la cadena
        indexCadena++;                      //Se incrementa el índice
    }
}



/******************FUNCIONES*******************************/


/***************************************************************
 * calcularCaminoCorto: selecciona la referencia angular que
 * produce el menor recorrido entre la posición actual y tres
 * posibles setpoints equivalentes (setpoint0, ±360°). Evalúa
 * la distancia a cada ramal y retorna el que minimiza el
 * desplazamiento angular.
 * Entradas: pos (posición actual), setpoint0 (referencia base).
 * Salida: setpoint equivalente que implica el camino más corto.
 * Globales: ninguna.
 ***************************************************************/
float calcularCaminoCorto(float pos, float setpoint0){  
    float setpoint1 = setpoint0 - 360.0;                //Se calcula el setpoint en el ramal inferior
    float setpoint2 = setpoint0 + 360.0;                //Se calcula el setpoint en el ramal superior
    float camino1 = abs(setpoint0 - pos);               //Se obtiene el largo del camino para el setpoint0
    float camino2 = abs(setpoint1 - pos);               //Se obtiene el largo del camino para el setpoint1
    float camino3 = abs(setpoint2 - pos);               //Se obtiene el largo del camino para el setpoint2
    if((camino1<=camino2)&&(camino1<=camino3)){         //Si el camino1 es el menor de todos
        return setpoint0;                               //Se devuelve camino1
    }else if((camino2<=camino1)&&(camino2<=camino3)){   //Si el camino2 es el menor de todos
        return setpoint1;                               //Se devuelve camino2
    }else{                                              //De lo contrario
        return setpoint2;                               //Camino3 es el menor de todos y se lo devuelve
    }
}

/***************************************************************
 * leerPotenciometros: lee ambos potenciómetros, actualiza sus
 * tablas de historial y aplica detección de zona muerta según
 * el umbral. Si la variación es grande, activa zona muerta; si
 * hay 3 lecturas estables, la desactiva. Actualiza lecturaOut
 * solo cuando no hay zona muerta.
 * Globales: potPerilla, potEngranaje, umbral.
 * Llama: leer_adc(), desplazarTabla16().
 ***************************************************************/
void leerPotenciometros(void){
    potPerilla.lecturaIn = leer_adc(1);                             //Leer potenciometro de la perilla
    desplazarTabla16(potPerilla.tabla,potPerilla.lecturaIn,2);      //Se acarrea el nuevo valor leido
    if((potPerilla.tabla[0]>=potPerilla.tabla[1]+UMBRAL_ZONA_MUERTA)||(potPerilla.tabla[1]>=potPerilla.tabla[0]+UMBRAL_ZONA_MUERTA)){ //Si la diferencia de los valores leidos consecutivamente superan el umbral
        potPerilla.zonaMuerta = 1;              //Se activa la zona muerta para el potenciometro de la perilla
        potPerilla.contCoindicencias = 0;       //Se resetea el número de coincidencias
    }else if(potPerilla.zonaMuerta){            //Si se la zona muerta se enceuntra activada y no ocurrió lo anterior
        potPerilla.contCoindicencias++;         //Se incrementa el número de coincidencias
        if(potPerilla.contCoindicencias==3){    //Si se llegan a las 3 coincidencias
            potPerilla.contCoindicencias = 0;   //Se resetea el número de coincidencias
            potPerilla.zonaMuerta = 0;          //De descarta la zona muerta
        }
    }
    if(!potPerilla.zonaMuerta){                 //Si no se encuentra en la zona muerta
        potPerilla.lecturaOut = potPerilla.lecturaIn;       //La lectura que muestra el potenciometro es igual la la lectura resientemente hecha
    }
    //Lo mismo para el potenciometro del engranaje
    potEngranaje.lecturaIn = leer_adc(0);           //Leer potenciometro de la perilla
    desplazarTabla16(potEngranaje.tabla,potEngranaje.lecturaIn,2);      //
    if((potEngranaje.tabla[0]>=potEngranaje.tabla[1]+UMBRAL_ZONA_MUERTA)||(potEngranaje.tabla[1]>=potEngranaje.tabla[0]+UMBRAL_ZONA_MUERTA)){     //
        potEngranaje.zonaMuerta = 1;                //
        potEngranaje.contCoindicencias = 0;         //
    }else if(potEngranaje.zonaMuerta){              //
        potEngranaje.contCoindicencias++;           //
        if(potEngranaje.contCoindicencias==3){      //
            potEngranaje.contCoindicencias = 0;     //
            potEngranaje.zonaMuerta = 0;            //
        }
    }
    if(!potEngranaje.zonaMuerta){                   //
        potEngranaje.lecturaOut = potEngranaje.lecturaIn;   //
    }
}

/***************************************************************
 * obtenerSetPoint: actualiza la referencia según el modo de
 * control seleccionado. En modos de posición usa el valor del
 * potenciómetro o del comando serial, aplicando camino corto si
 * está habilitado. En modos de velocidad asigna la referencia
 * desde potenciómetro o comando.
 * Globales: modoActual, potPerilla, cmdSetPoint, posicion,
 * refPos, refPosInner, refVel, caminoCorto.
 * Llama: calcularCaminoCorto().
 ***************************************************************/
void obtenerSetPoint(void){
    switch(modoActual){
        case modoPosPot:                                           //Si la variable de control es la posición y la referencia es por potenciómetro
            refPos = potPerilla.lecturaOut*ADC2deg;                //Referencia de posición por potenciometro
            if(caminoCorto){                                        //Si se enceuntra activada la opción de camino corto
                refPosInner = calcularCaminoCorto(posicion, refPos);    //Se calcula el nuevo setpoint modificado
            }else{
                refPosInner = refPos;                               //Caso contrario no hay nuevo setpoint modificado
            }
            break;
        case modoVelPot:                                            //Si la variable de control es la velocidad y la referencia es por potenciómetro
            refVel = potPerilla.lecturaOut*ADC2RPM-VEL_MAX_MOTOR_RPM;        //Referencia de velocidad por potenciometro
            break;
        case modoPosCmd:                                            //Si la variable de control es la posición y la referencia es por terminal
            refPos = cmdSetPoint;                                   //Referencia de posición por comando serial
            if(caminoCorto){                                        //Si se enceuntra activada la opción de camino corto se calcula el setopoint correspondiente
                refPosInner = calcularCaminoCorto(posicion, refPos);    //Se calcula el nuevo setpoint modificado
            }else{
                refPosInner = refPos;                               //Caso contrario no hay nuevo setpoint modificado
            }
            break;
        case modoVelCmd:                                            //Si la variable de control es la velocidad y la referencia es por terminal
            refVel = cmdSetPoint;                                   //Referencia de velocidad por comando serial
            break;
        case modoVoltPot:
            voltaje = potPerilla.lecturaOut*ADC2VOLT-VOLT_MAX;
            break;
        case modoVoltCmd:
            voltaje = cmdSetPoint;
            break;
    }
}

/***************************************************************
 * calcularVelocidad: convierte los pulsos del encoder en RPM.
 * Si hay pulsos, obtiene el sentido desde el CLC1 y asigna
 * velocidad positiva u negativa según el giro. Actualiza el
 * LED indicador del sentido.
 * Globales: npulsos, velocidad, sentido, TMR2RPM, PORTC.LED3.
 * Llama: ninguna.
 ***************************************************************/
void calcularVelocidad(void){
    velocidad = npulsos;                        //Se iguala la velocidad al número de pulsos leidos
    if(npulsos){                                //Si los pulsos leidos son mayores a 0 se multiplica por TMR2RPM para convertir a RPM con su signo respectivo
        sentido = CLC.CLC1.CLC1CON.LC1OUT;      //Se obtiene el sentido del de giro a partir del módulo CLC1
        if(sentido){
            velocidad = velocidad*TMR2RPM;      //Sentido horario (referente al usuario)
            PORTC.LED3 = 0;
        }else{
            velocidad = -velocidad*TMR2RPM;   //Sentido antihorario (referente al usuario)
            PORTC.LED3 = (modoActual!=modoOff);
        }
    }
}

/***************************************************************
 * controlar: ejecuta la acción de control según el modo
 * (posición/velocidad) y el tipo de lazo seleccionado. Llama
 * al controlador correspondiente: cascada, proporcional, PI,
 * lazo abierto o todo/nada según corresponda.
 * Globales: modoActual, tipoC.
 * Llama: controlCascadaPosicion(), control_P_Posicion(),
 * controlTodoNadaPosicion(), controlAbiertoVelocidad(),
 * control_PI_Velocidad(), controlTodoNadaVelocidad().
 ***************************************************************/
void controlar(void){
    if((modoActual==modoPosPot)||(modoActual==modoPosCmd)){     //Si se quiere controlar la posición
        switch(tipoC){
            case CASCADA:                       //Si se seleccionó el control en cascada
                controlCascadaPosicion();
                break;
            case C_P:                           //Si se seleccionó el control proporcional
                control_P_Posicion();
                break;
            case TODONADA:                      //Si se seleccionó el control todo o nada
                controlTodoNadaPosicion();
                break;
        }
    }else if((modoActual==modoVelPot)||(modoActual==modoVelCmd)){   //Si se quiere controlar la velocidad
        switch(tipoC){
            case LAZOABIERTO:                       //Si se seleccionó el control de lazo abierto
                controlAbiertoVelocidad();
                break;
            case C_PI:                              //Si se seleccionó el control proporcional integral
                control_PI_Velocidad();
                break;
            case TODONADA:                          //Si se seleccionó el control todo o nada
                controlTodoNadaVelocidad();
                break;
        }
    }else if((modoActual==modoVoltPot)||(modoActual==modoVoltCmd)){
        u_motor = voltaje*VOLT2DC;
        controlarMotor(u_motor,0);
    }
}

/***************************************************************
 * controlCascadaPosicion: implementa el lazo en cascada para
 * control de posición. Calcula error de posición, genera la
 * referencia de velocidad, obtiene el error de velocidad y
 * actualiza la tabla del PI. Calcula el PWM mediante producto
 * punto y aplica la acción de control al motor.
 * Globales: errPos, refPosInner, posicion, refVel, velocidad,
 * errVel, tabla_error_vel, tabla_b, a, u_motor.
 * Llama: desplazarTabla(), productoPunto(), controlarMotor().
 ***************************************************************/
void controlCascadaPosicion(void){
    errPos = refPosInner - posicion;                 //Calculo del error de posicion
    if(abs(errPos)<ERROR_MIN_POS){
        refVel =  0;
    }else{
        refVel = errPos*Kp;                         //Calculo del setpoint de velocidad
    }
    errVel = refVel - velocidad;                //Calculo del error de velocidad
    desplazarTabla(tabla_error_vel, errVel, 2);       //Guardar velocidad actual del motor
    u_motor = productoPunto(tabla_error_vel,tabla_b,2)-a*u_motor;   //Calculo del PWM del motor (acción de control del motor)
    controlarMotor(u_motor,1);                    //Aplicación de la acción de control al motor
}

/***************************************************************
 * control_P_Posicion: implementa el control proporcional de
 * posición. Calcula el error angular, genera la referencia de
 * velocidad mediante la ganancia Kpp y aplica directamente la
 * acción de control al motor.
 * Globales: errPos, refPosInner, posicion, refVel, Kpp.
 * Llama: controlarMotor().
 ***************************************************************/
void control_P_Posicion(void){
    errPos = refPosInner - posicion;                 //Calculo del error de posicion
    if(abs(errPos)<ERROR_MIN_POS){
        u_motor = 0;
    }else{
        u_motor = errPos*Kpp;                         //Calculo del setpoint de velocidad
    }
    controlarMotor(u_motor,1);                    //Aplicación de la acción de control al motor
}

/***************************************************************
 * controlTodoNadaPosicion: implementa el control todo/nada de
 * posición. Calcula el error angular y aplica una acción fija
 * positiva o negativa si el error supera ±1°, o cero si está
 * dentro de la banda muerta.
 * Globales: errPos, refPosInner, posicion.
 * Llama: controlarMotor().
 ***************************************************************/
void controlTodoNadaPosicion(void){
    errPos = refPosInner - posicion;                 //Calculo del error de posicion
    if(errPos>ERROR_MIN_POS){                     //Si el error es positivo
        controlarMotor(DCpos,1);           //Se aplica una acción de control positiva
    }else if(errPos<-ERROR_MIN_POS){              //Si el error es negativo
        controlarMotor(-DCpos,1);          //Se aplica una acción de control negativa
    }else{
        controlarMotor(0.0,1);            //Caso contrario no se aplica acción de control
    }
}

/***************************************************************
 * control_PI_Velocidad: implementa el control PI de velocidad.
 * Calcula el error, actualiza la tabla del controlador, obtiene
 * el PWM mediante producto punto y aplica la acción de control
 * al motor.
 * Globales: errVel, refVel, velocidad, tabla_error_vel,
 * tabla_b, a, u_motor.
 * Llama: desplazarTabla(), productoPunto(), controlarMotor().
 ***************************************************************/
void control_PI_Velocidad(void){
    errVel = refVel - velocidad;                //Calculo del error de velocidad
    desplazarTabla(tabla_error_vel, errVel, 2);       //Guardar velocidad actual del motor
    u_motor = productoPunto(tabla_error_vel,tabla_b,2)-a*u_motor;   //Calculo del PWM del motor (acción de control del motor)
    controlarMotor(u_motor,1);                    //Aplicación de la acción de control al motor
}

/***************************************************************
 * controlAbiertoVelocidad: implementa el control de velocidad
 * en lazo abierto. Calcula el error solo para visualización y
 * obtiene el PWM directamente a partir de la referencia usando
 * la conversión RPM?DutyCycle. Aplica la acción al motor.
 * Globales: errVel, refVel, velocidad, u_motor, RPM2DC.
 * Llama: controlarMotor().
 ***************************************************************/
void controlAbiertoVelocidad(void){
    errVel = refVel - velocidad;                //Calculo del error de velocidad (solo para mostrar, no se usa para el control)
    u_motor = refVel*RPM2DC;   //Calculo del PWM del motor (acción de control del motor)
    controlarMotor(u_motor,1);                    //Aplicación de la acción de control al motor
}

/***************************************************************
 * controlTodoNadaVelocidad: implementa el control todo/nada de
 * velocidad. Calcula el error y aplica una acción fija máxima
 * positiva o negativa cuando supera ±3 RPM en el mismo sentido
 * que la referencia; en caso contrario, aplica cero.
 * Globales: errVel, refVel, velocidad.
 * Llama: controlarMotor().
 ***************************************************************/
void controlTodoNadaVelocidad(void){
    errVel = refVel - velocidad;                //Calculo del error de velocidad
    if((errVel>ERROR_MIN_VEL)&&(refVel>0)){               //Si el error es positivo y la referencia es positiva
        controlarMotor(DCvel,1);                   //Se aplica la acción de control positiva máxima
    }else if((errVel<-ERROR_MIN_VEL)&&(refVel<0)){        //Si el error es negativo y la referencia es negativa
        controlarMotor(-DCvel,1);                  //Se aplica la acción de control negativa mínima
    }else{
        controlarMotor(0.0,1);                    //Caso contrario no se aplica acción de control
    }
}

/***************************************************************
 * ejecutarOrden: procesa la cadena recibida por UART,
 * separando comandos por '=', ',' o fin de cadena. Alterna
 * entre comandos izquierdos y derechos aplicando decisiones1
 * y decisiones2. Ignora espacios y reinicia el índice al final.
 * Globales: msj2[], indexCadena.
 * Llama: decisiones1(), decisiones2().
 ***************************************************************/
void ejecutarOrden(void){
    char cadena[15];        //Cadena donde se extra cada comando unitario
    int j = 0;              //Indice de la cadena
    int1 det = 0;           //Comando a la izquierda o a la derecha
    int modo = 0;           //variable auxiliar para POS o VEL
    for(int i=0;i<=indexCadena;i++){
        if((msj2[i] == '=')||(msj2[i] == '\0')||(msj2[i] == ',')){        //Caracteres que separan comandos de una instrucción
            cadena[j] = '\0';                   //Se agrega el 0 al final de la cadena
            if(!det){                           //Si el comando se enceuntra a la izquierda de un terminador
                decisiones1(cadena, i, &modo);  //Se aplica el filtro de decisiones 1
                det=1;
            }else{                              //Si el comando se enceunra a la derecha de un terminador
                decisiones2(cadena, modo);        //Se aplica el filtro de decisiones 2
                det=0;
            }
            j=0;
        }else if(msj2[i]!=' '){         //Se ignoran espacios en blanco
            cadena[j]=msj2[i];          //Extracción de comando en la cadena
            j++;                        //Se incrementa el índice de cadena
        }
    }
    indexCadena = 0;            //Reseteo del índice de la cadena
}

/***************************************************************
 * decisiones1: interpreta el comando ubicado a la izquierda de
 * un separador. Configura modo de control, tipo de lazo,
 * parámetros editables, modo de envío, activación/desactivación
 * del control y opciones especiales (camino corto, info, menú).
 * Ejecuta acciones inmediatas como apagar PWM o mostrar datos.
 * Globales: modoActual, tipoC, modoEnvio, activado, variable,
 * caminoCorto, u_motor, LEDs, msj2[], etc.
 * Llama: turnOffPWM(), mensajeInicial(), printf().
 ***************************************************************/
void decisiones1(char *cadena, int i,int *modo){
    if((stricmp(cadena,com1)==0)&&(msj2[i] == '=')){                        //Comparación del comando extraido con el comando "POS"
        if(modoEnvio == normal){                        //Si esta en una comunicación con el usuario y no con MATLAB procede a dar el mensaje de retroalimentación
            printf(imprimirC,"\n\rControl de posicion \0");
        }
        *modo = 2;
    }else if((stricmp(cadena,com2)==0)&&(msj2[i] == '=')){                  //Comparación del comando extraido con el comando "VEL"
        if(modoEnvio == normal){
            printf(imprimirC,"\n\rControl de velocidad \0");
        }
        *modo = 1;
    }else if((stricmp(cadena,com25)==0)&&(msj2[i] == '=')){
        if(modoEnvio == normal){
            printf(imprimirC,"\n\rControl por voltaje \0");
        }
        *modo = 3;
    }else if((stricmp(cadena,com4)==0)&&(msj2[i] == '\0')){     //Comparación del comando extraido con el comando "OFF"
        if(modoEnvio == normal){
            printf(imprimirC,"\n\rControl apagado.\n\r\0");
        }
        modoActual = modoOff;
        tipoC = NO_SELECTED;
        u_motor = 0.0;              //Resetear acción del control
        activado = 0;
        turnOffPWM();               //Apagar módulos PWM
        PORTC.LED1 = 0;
        PORTC.LED2 = 0;
        PORTC.LED3 = 0;
        PORTC.LED4 = 0;
        break;
    }else if((stricmp(cadena,com5)==0)&&(msj2[i] == '\0')){     //Comparación del comando extraido a la izquierda con el comando "norm" para comunicación con usuario
        modoEnvio = normal;
        break;
    }else if((stricmp(cadena,com6)==0)&&(msj2[i] == '\0')){     //Comparación del comando extraido a la izquierda con el comando "matl" para comunicación con MATLAB
        modoEnvio = matlab;
        break;
    }else if((stricmp(cadena,com8)==0)&&(msj2[i] == '=')){      //Comparación del comando extraido con el comando "KP_VEL" para editar el parámetro del controlador "b0"
        if((tipoC==CASCADA)||(tipoC==C_PI)){
            variable = EDIT_KP_VEL;
        }else{
            printf(imprimirC,"\r\nNo se puede editar la ganancia.\r\n\0");
            break;
        }
    }else if((stricmp(cadena,com9)==0)&&(msj2[i] == '=')){      //Comparación del comando extraido con el comando "KI_VEL" para editar el parámetro del controlador "b1"
        if((tipoC==CASCADA)||(tipoC==C_PI)){
            variable = EDIT_KI_VEL;
        }else{
            printf(imprimirC,"\r\nNo se puede editar la ganancia.\r\n\0");
            break;
        }                    
    }else if((stricmp(cadena,com10)==0)&&(msj2[i] == '=')){     //Comparación del comando extraido con el comando "KP_POS" para editar el parámetro del controlador "Kp"
        if((tipoC==CASCADA)||(tipoC==C_P)){
            variable = EDIT_KP_POS;
        }else{
            printf(imprimirC,"\r\nNo se puede editar la ganancia.\r\n\0");
            break;
        }                    
    }else if((stricmp(cadena,com24)==0)&&(msj2[i] == '=')){
        if(tipoC==TODONADA){
            variable = EDIT_DC;
        }else{
            printf(imprimirC,"\r\nNo se puede editar la ganancia.\r\n\0");
            break;
        } 
    }else if((stricmp(cadena,com11)==0)&&(msj2[i] == '\0')){
        mostrarInfo = 1;
        break;
    }else if((stricmp(cadena,com12)==0)&&(msj2[i] == '\0')){   //Si se desea saber el valor de todos los parámetros del controlador se ingresa solo "?"
        if(tipoC==CASCADA){
            printf(imprimirC,"\r\n- KP_VEL = %.6f\r\n\0",tabla_KPI_continuo[0]);
            printf(imprimirC,"- KI_VEL = %.6f\r\n\0",tabla_KPI_continuo[1]);
            printf(imprimirC,"- KP_POS = %.6f\r\n\0",Kp);
        }else if(tipoC==C_PI){
            printf(imprimirC,"\r\n- KP_VEL = %.6f\r\n\0",tabla_KPI_continuo[0]);
            printf(imprimirC,"- KI_VEL = %.6f\r\n\0",tabla_KPI_continuo[1]);
        }else if(tipoC==C_P){
            printf(imprimirC,"\r\n- KP_POS = %.6f\r\n\0",Kpp);
        }else if((tipoC==TODONADA)&&((modoActual==modoPosPot)||(modoActual==modoPosCmd))){
            printf(imprimirC,"\r\n- DC = %.6f\r\n\0",DCposOut);
        }
        else if((tipoC==TODONADA)&&((modoActual==modoVelPot)||(modoActual==modoVelCmd))){
            printf(imprimirC,"\r\n- DC = %.6f\r\n\0",DCvelOut);
        }else{
            printf(imprimirC,"\r\nNo hay parametros.\r\n\0");
        }
        break;
    }else if((stricmp(cadena,com13)==0)&&(msj2[i] == '\0')){
        if(modoActual!=modoOff){
            activado = 1;
            if(modoEnvio == normal){
                printf(imprimirC,"\n\rControl activado.\n\r\0");
            }
        }else{
            printf(imprimirC,"\n\rSeleccione un modo de control primero.\n\r\0");
        }
        break;
    }else if((stricmp(cadena,com14)==0)&&(msj2[i] == '\0')){
        if((modoActual==modoPosPot)||(modoActual==modoPosCmd)){
            printf(imprimirC,"\n\r-CASCADE\n\r-P\n\r-TN\n\r\0");
        }else if((modoActual==modoVelPot)||(modoActual==modoVelCmd)){
            printf(imprimirC,"\n\r-PI\n\r-LA\n\r-TN\n\r\0");
        }else{
            printf(imprimirC,"\n\rSeleccione un modo de control primero.\n\r\0");
        }
        break;
    }else if((stricmp(cadena,com15)==0)&&(msj2[i] == '\0')){
        if((modoActual==modoPosPot)||(modoActual==modoPosCmd)){
            tipoC = CASCADA;
            if(modoEnvio == normal){
                printf(imprimirC,"\n\rControl cascada seleccionado.\n\r\0");
            }
        }else{
            printf(imprimirC,"\n\rNo se puede asignar este tipo de control.\n\r\0");
        }
        break;
    }else if((stricmp(cadena,com16)==0)&&(msj2[i] == '\0')){
        if((modoActual==modoPosPot)||(modoActual==modoPosCmd)){
            tipoC = C_P;
            if(modoEnvio == normal){
                printf(imprimirC,"\n\rControl proporcional seleccionado.\n\r\0");
            }
        }else{
            printf(imprimirC,"\n\rNo se puede asignar este tipo de control.\n\r\0");
        }
        break;
    }else if((stricmp(cadena,com17)==0)&&(msj2[i] == '\0')){
        if((modoActual==modoVelPot)||(modoActual==modoVelCmd)){
            tipoC = C_PI;
            if(modoEnvio == normal){
                printf(imprimirC,"\n\rControl Proporcional-Integral seleccionado.\n\r\0");
            }
        }else{
            printf(imprimirC,"\n\rNo se puede asignar este tipo de control.\n\r\0");
        }
        break;
    }else if((stricmp(cadena,com18)==0)&&(msj2[i] == '\0')){
        if(modoActual!=modoOff){
            tipoC = TODONADA;
            if(modoEnvio == normal){
                printf(imprimirC,"\n\rControl Todo o Nada seleccionado.\n\r\0");
            }
        }else{
            printf(imprimirC,"\n\rNo se puede asignar este tipo de control.\n\r\0");
        }
        break;
    }else if((stricmp(cadena,com19)==0)&&(msj2[i] == '\0')){
        if((modoActual==modoVelPot)||(modoActual==modoVelCmd)){
            tipoC = LAZOABIERTO;
            if(modoEnvio == normal){
                printf(imprimirC,"\n\rControl de lazo abierto seleccionado.\n\r\0");
            }
        }else{
            printf(imprimirC,"\n\rNo se puede asignar este tipo de control.\n\r\0");
        }
        break;
    }else if((stricmp(cadena,com20)==0)&&(msj2[i] == '\0')){
        mensajeInicial();
        break;
    }else if((stricmp(cadena,com21)==0)&&(msj2[i] == '\0')){
        if((modoActual==modoPosPot)||(modoActual==modoPosCmd)){
            caminoCorto = 1;
            if(modoEnvio == normal){
                printf(imprimirC,"\n\rCamino corto seleccionado.\n\r\0");
            }
        }else{
            printf(imprimirC,"\n\rNo se puede asignar.\n\r\0");
        }
        break;
    }else if((stricmp(cadena,com22)==0)&&(msj2[i] == '\0')){
        if((modoActual==modoPosPot)||(modoActual==modoPosCmd)){
            caminoCorto = 0;
            if(modoEnvio == normal){
                printf(imprimirC,"\n\rCamino normal seleccionado.\n\r\0");
            }
        }else{
            printf(imprimirC,"\n\rNo se puede asignar.\n\r\0");
        }
        break;
    }else if((stricmp(cadena,com23)==0)&&((msj2[i] == '\0')||(msj2[i] == '='))){
        if((modoActual!=modoOff)&&(activado)){
            if(msj2[i] == '\0'){
                activado = 0;
                turnOffPWM();               //Apagar módulos PWM
                u_motor = 0.0;              //Resetear acción del control
                if(modoEnvio == normal){
                    printf(imprimirC,"\n\rControl pausado.\n\r\0");
                }
                break;
            }
        }else{
            printf(imprimirC,"\n\rSeleccione un modo o active el control primero.\n\r\0");
            break;
        }
    }else{                  //En caso de no coincidir el comando introducido con ninguno de los existentes se informa
        printf(imprimirC,"\n\rComando desconocido o incorrecto 1.\n\r\0");
        printf(imprimirC,"No se aplico ningun cambio.\n\r\0");
        break;
    }
}

/***************************************************************
 * truncar: limita un valor flotante dentro de un rango definido.
 * Si v es menor o igual al límite inferior, devuelve lim.
 * Si v es mayor o igual al límite superior, devuelve lsup.
 * En caso contrario, retorna v sin modificar.
 * Globales: ninguna.
 * Llama: ninguna.
 ***************************************************************/
float truncar(float v, float lim, float lsup){
    if(v<=lim){
        return lim;
    }else if(v>=lsup){
        return lsup;
    }else{
        return v;
    }
}

/***************************************************************
 * resetPosTipoControl: restablece el tipo de control a CASCADA
 * cuando el valor actual no es válido o corresponde a modos
 * iniciales. Si tipoC está en NO_SELECTED, C_PI o LAZOABIERTO,
 * fuerza la selección del modo CASCADA.
 * Globales: tipoC.
 * Llama: ninguna.
 ***************************************************************/
void resetPosTipoControl(void){
    if((tipoC==NO_SELECTED)||(tipoC==C_PI)||(tipoC==LAZOABIERTO)){
        tipoC = CASCADA;
    }
}

/***************************************************************
 * resetVelTipoControl: ajusta el tipo de control al modo C_PI
 * cuando el valor actual no es válido o corresponde a modos
 * iniciales. Si tipoC está en NO_SELECTED, C_P o CASCADA,
 * fuerza la selección del modo C_PI.
 * Globales: tipoC.
 * Llama: ninguna.
 ***************************************************************/
void resetVelTipoControl(void){
    if((tipoC==NO_SELECTED)||(tipoC==C_P)||(tipoC==CASCADA)){
        tipoC = C_PI;
    }
}

/***************************************************************
 * decisiones2: interpreta el comando ubicado a la derecha de un
 * separador. Gestiona selección por potenciómetro, ingreso de
 * valores numéricos para posición/velocidad, validación de
 * rangos, conversión de unidades y asignación del modo. También
 * actualiza parámetros del controlador cuando está activo el
 * modo edición. Reinicia tiempos y actualiza LEDs según modo.
 * Globales: modoActual, tipoC, modoEnvio, variable, cmdSetPoint,
 * tabla_tiempo, LEDs, tabla_KPI_continuo, tabla_b, Kp, Kpp, a.
 * Llama: printf(), es_flotante(), atof(), turnOffPWM().
 ***************************************************************/
void decisiones2(char *cadena, int modo){
    if((stricmp(cadena,com3)==0)&&(modo!=0)){                //Comparación del comando extraido a la derecha con el comando "POT" para comunicación con usuario
        if(modoEnvio == normal){                //Si esta en una comunicación con el usuario y no con MATLAB procede a dar el mensaje de retroalimentación
            printf(imprimirC,"por potenciometro.\n\r\0");
        }
        if(modo==1){                        //Si la variable de control es la velocidad entonces es controlada por el potenciómetro
            modoActual = modoVelPot;        //La variable de control es la velocidad y la referencia es por potenciómetro
            resetVelTipoControl();          //Se evalua el reseteo del tipo de controlador por default de velocidad
            PORTC.LED1 = 0;                 //LED de control de posición apagado
            PORTC.LED2 = 1;                 //LED de control de velocidad encendido
            PORTC.LED4 = 1;                 //LED de referencia por potenciómetro encendido
        }else if(modo==2){                      //Si la variable de control es la posición entonces es controlada por el potenciómetro
            modoActual = modoPosPot;        //La variable de control es la posición y la referencia es por potenciómetro
            resetPosTipoControl();          //Se evalua el reseteo del tipo de controlador por default de posición
            PORTC.LED1 = 1;                 //LED de control de posición encendido
            PORTC.LED2 = 0;                 //LED de control de velocidad apagado
            PORTC.LED4 = 1;                 //LED de referencia por potenciómetro encendido
        }else if(modo==3){
            modoActual = modoVoltPot;       //La acción de control es el voltaje controlado por la perilla
            tipoC = NO_SELECTED;            //Se deselecciona el tipo de controlador
            PORTC.LED1 = 0;                 //LED de control de posición apagado
            PORTC.LED2 = 0;                 //LED de control de velocidad apagado
            PORTC.LED4 = 1;                 //LED de referencia por potenciómetro encendido
        }
        tabla_tiempo[0] = 0;                    //Se resetea la tabla del tiempo de procesamiento
        tabla_tiempo[1] = 0;
    }else if(es_flotante(cadena)){      //Si el comando extradio a la derecha es un número
        float prueba = atof(cadena);    //Se extrae el número flotante
        if(variable == NO_EDIT){        //Si no está en modo edición de variables
            if((modoEnvio == normal)&&(modo!=0)){    //Se hace la retroalimentación si la comunicación es con el usuario
                printf(imprimirC,"por consola.\n\r\0");
            }
            if(modo==1){        //Si la variable de control es la velocidad
                prueba = truncar(prueba,-VEL_MAX_ENGRANAJE_RPM,VEL_MAX_ENGRANAJE_RPM);//Se evalua que el valor esté en el rango correcto, de lo contrario se trunca el valor
                cmdSetPoint = prueba*ENG2MOT;           //Se convierte la velocidad al eje del motor
                modoActual = modoVelCmd;        //La variable de control es la velocidad controlada por el valor introducido
                resetVelTipoControl();          //Se evalua si es necesario resetear el tipo de control por default de la velocidad
                PORTC.LED1 = 0;                 //LED de control de posición apagado
                PORTC.LED2 = 1;                 //LED de control de velocidad encendido
                PORTC.LED4 = 0;                 //LED de referencia por potenciómetro apagado
                tabla_tiempo[0] = 0;            //Se resetea la tabla del tiempo de procesamiento
                tabla_tiempo[1] = 0;
            }else if(modo==2){          //Si la variable de control es la posición
                prueba = truncar(prueba,-ANGULO_MAX_GRADOS,ANGULO_MAX_GRADOS);//Se evalua que el valor esté en el rango correcto, de lo contrario se trunca el valor
                cmdSetPoint = prueba + ANGULO_MAX_GRADOS;           //Se convierte a la posición absoluta
                resetPosTipoControl();          //Se evalua si es neceasrio resetear el tipo de control por default de posición
                modoActual = modoPosCmd;        //La variable de control es la posición controlada por el valor introducido
                PORTC.LED1 = 1;                 //LED de control de posición encendido
                PORTC.LED2 = 0;                 //LED de control de velocidad apagado
                PORTC.LED4 = 0;                 //LED de referencia por potenciómetro apagado
                tabla_tiempo[0] = 0;            //Se resetea la tabla del tiempo de procesamiento
                tabla_tiempo[1] = 0;
            }else if(modo==3){
                prueba = truncar(prueba,-VOLT_MAX,VOLT_MAX);//Se evalua que el valor esté en el rango correcto, de lo contrario se trunca el valor
                cmdSetPoint = prueba;           //Se convierte a la posición absoluta
                tipoC = NO_SELECTED;            //Se deselecciona el tipo de controlador
                modoActual = modoVoltCmd;       //La acción de control es el voltaje introducido por comando
                PORTC.LED1 = 0;                 //LED de control de posición apagado
                PORTC.LED2 = 0;                 //LED de control de velocidad apagado
                PORTC.LED4 = 0;                 //LED de referencia por potenciómetro apagado
                tabla_tiempo[0] = 0;            //Se resetea la tabla del tiempo de procesamiento
                tabla_tiempo[1] = 0;
            }else if(modo==0){
                prueba = truncar(prueba,0.0,DELAY_MAX_MS);//Se evalua que el valor esté en el rango correcto, de lo contrario se trunca el valor
                tiempoDelay = (unsigned int16)prueba;   //Se convierte el tipo de variable a entero sin signo
                activado = 0;               //Se desactiva el control
                turnOffPWM();               //Apagar módulos PWM
                u_motor = 0.0;              //Resetear acción del control
                pausarConDelay = 1;         //Se activa el flag de pausa con delay en ms
            }
        }else{      //Si está en modo edición de variables
            switch(variable){
                case EDIT_KP_VEL:
                    if(modoEnvio == normal){        //Se hace la retroalimentación si la comunicación es con el usuario
                        printf(imprimirC,"\n\rValor de \"Kp_vel\" actualizado.\n\r\0");
                    }
                    tabla_KPI_continuo[0] = prueba;
                    tabla_b[0] = tabla_KPI_continuo[1]*Ts*0.5 + tabla_KPI_continuo[0];            //Se actualiza el valor de "b0"
                    tabla_b[1] = tabla_KPI_continuo[1]*Ts*0.5 - tabla_KPI_continuo[0];            //Se actualiza el valor de b1
                    break;
                case EDIT_KI_VEL:
                    if(modoEnvio == normal){        //Se hace la retroalimentación si la comunicación es con el usuario
                        printf(imprimirC,"\n\rValor de \"Ki_vel\" actualizado.\n\r\0");
                    }
                    tabla_KPI_continuo[1] = prueba;
                    tabla_b[0] = tabla_KPI_continuo[1]*Ts*0.5 + tabla_KPI_continuo[0];            //Se actualiza el valor de "b0"
                    tabla_b[1] = tabla_KPI_continuo[1]*Ts*0.5 - tabla_KPI_continuo[0];            //Se actualiza el valor de b1
                    break;
                case EDIT_KP_POS:
                    if(modoEnvio == normal){        //Se hace la retroalimentación si la comunicación es con el usuario
                        printf(imprimirC,"\n\rValor de \"Kp_pos\" actualizado.\n\r\0");
                    }
                    if(tipoC==CASCADA){
                        Kp = prueba;                //Se actualiza el valor de "Kp"
                    }else{
                        Kpp = prueba;                //Se actualiza el valor de "Kp"
                    }
                    break;
                case EDIT_DC:
                    if(modoEnvio == normal){        //Se hace la retroalimentación si la comunicación es con el usuario
                        printf(imprimirC,"\n\rValor de \"DC\" actualizado.\n\r\0");
                    }
                    if((modoActual==modoPosPot)||(modoActual==modoPosCmd)){
                        DCposOut = truncar(prueba,0.0,100.0);                //Se actualiza el valor de "DC"
                        DCpos = 0.8*DCposOut;                                //Truncamiento del valor de DC
                    }else{
                        DCvelOut = truncar(prueba,0.0,100.0);                //Se actualiza el valor de "DC"
                        DCvel = 0.8*DCvelOut;                                //Truncamiento del valor de DC
                    }
                    break;
            }
            tabla_tiempo[0] = 0;        //Se resetea la tabla del tiempo de procesamiento
            tabla_tiempo[1] = 0;
            variable = NO_EDIT;         //Se resetea el modo de edición
        }
    }else{          //Si el comando a la derecha no es POT ni ningún número, entonces es incorrecta la orden
        printf(imprimirC,"\n\rComando desconocido 2.\n\r\0");
        printf(imprimirC,"No se aplico ningun cambio.\n\r\0");
        break;
    }
}

/***************************************************************
 * inicializarPotenciometrosVirtuales: reinicia las variables
 * internas de ambos potenciómetros virtuales. Limpia tablas,
 * contador de coincidencias y estado de zona muerta para dejar
 * el sistema en condiciones iniciales.
 * Globales: potPerilla, potEngranaje.
 * Llama: ninguna.
 ***************************************************************/
void inicializarPotenciometrosVirtuales(void){
    potPerilla.contCoindicencias = 0;
    potPerilla.tabla[0] = 0;
    potPerilla.tabla[1] = 0;
    potPerilla.zonaMuerta = 0;
    potEngranaje.contCoindicencias = 0;
    potEngranaje.tabla[0] = 0;
    potEngranaje.tabla[1] = 0;
    potEngranaje.zonaMuerta = 0;
}

/***************************************************************
 * actualizarTablaVelocidad: mantiene los valores mínimo y
 * máximo del tiempo de procesamiento. Inicializa la tabla en
 * la primera llamada y luego actualiza el menor y mayor tiempo
 * registrado según corresponda.
 * Globales: tabla_tiempo[], tiempo.
 * Llama: ninguna.
 ***************************************************************/
void actualizarTablaVelocidad(void){
    if(tabla_tiempo[0]==0){                         //Inicialización de la tabla
        tabla_tiempo[0]=tiempo;
        tabla_tiempo[1]=tiempo;
    }else if(tabla_tiempo[0]>tiempo){               //Busqueda del menor tiempo
        tabla_tiempo[0]=tiempo;
    }else if(tabla_tiempo[1]<tiempo){               //Busqueda del mayor tiempo
        tabla_tiempo[1]=tiempo;
    }
}

/***************************************************************
 * mostrarDatosPosicion: muestra por LCD y por serial la
 * referencia y posición actual. Si se solicitó información,
 * imprime modo, tipo de control, camino corto, error y tiempos
 * de procesamiento. Luego actualiza la pantalla LCD con la
 * referencia y posición en grados.
 * Globales: refPos, refPosOut, posOut, tipoC, caminoCorto,
 * activado, errPos, tabla_tiempo[], mostrarInfo.
 * Llama: printf(), lcd_gotoxy(), lcd_putc().
 ***************************************************************/
void mostrarDatosPosicion(void){
    refPosOut = refPos-ANGULO_MAX_GRADOS;                   //Referencia de posición a mostrar
    if(mostrarInfo){                            //Si se pidió mostrar información serialmente
        printf(imprimirC,"\n\rModo: Control de posicion\n\r\0");
        printf(imprimirC,"Posicion: %.6f deg\n\r\0",posOut);
        printf(imprimirC,"Referencia: %.6f deg \0",refPosOut);
        if(modoActual==modoPosPot){
            printf(imprimirC,"(por potenciometro)\n\r\0");
        }else{
            printf(imprimirC,"(por teclado)\n\r\0");
        }
        switch(tipoC){
            case CASCADA:
                printf(imprimirC,"Tipo: Cascada\n\r\0");
                break;
            case C_P:
                printf(imprimirC,"Tipo: Proporcional\n\r\0");
                break;
            case TODONADA:
                printf(imprimirC,"Tipo: Todo o Nada\n\r\0");
                break;
        }
        if(caminoCorto){
            printf(imprimirC,"Camino corto: Activado\n\r\0");
        }else{
            printf(imprimirC,"Camino corto: Desactivado\n\r\0");
        }
        if(activado){
            printf(imprimirC,"Error:      %.6f deg\n\r\0",errPos);
            printf(imprimirC,"Tiempo de procesamiento maximo: %.6f ms\n\r\0",tabla_tiempo[1]*TMR2MS);
            printf(imprimirC,"Tiempo de procesamiento minimo: %.6f ms\n\r\0",tabla_tiempo[0]*TMR2MS);
        }
        mostrarInfo = 0;
    }
    //Mostrar información por el LCD
    lcd_gotoxy(1,1);
    lcd_putc("  Modo Posicion ");
    lcd_gotoxy(1,2);
    printf(lcd_putc,"Ref=%.0f ",refPosOut);
    lcd_gotoxy(9,2);
    printf(lcd_putc,"Pos=%.0f ",posOut);
}

/***************************************************************
 * mostrarDatosVelocidad: muestra por LCD y por serial la
 * velocidad actual y la referencia. Si se solicitó información,
 * imprime modo, tipo de control, error y tiempos de procesamiento.
 * Luego actualiza la pantalla LCD con la referencia y velocidad
 * en RPM del engranaje.
 * Globales: refVel, refVelOut, velocidad, velocidadOut, tipoC,
 * activado, errVel, tabla_tiempo[], mostrarInfo.
 * Llama: printf(), lcd_gotoxy(), lcd_putc().
 ***************************************************************/
void mostrarDatosVelocidad(void){
    refVelOut = refVel*MOT2ENG;                             //Velocidad de referencia a mostrar
    velocidadOut = velocidad*MOT2ENG;                       //Velocidad angular del engranaje a mostrar
    if(mostrarInfo){                                        //Si se pidió mostrar información serialmente
        printf(imprimirC,"\n\rModo: Control de velocidad\n\r\0");
        printf(imprimirC,"Velocidad: %.6f RPM\n\r\0",velocidadOut);
        printf(imprimirC,"Referencia: %.6f RPM \0",refVelOut);
        if(modoActual==modoVelPot){
            printf(imprimirC,"(por potenciometro)\n\r\0");
        }else{
            printf(imprimirC,"(por teclado)\n\r\0");
        }
        switch(tipoC){
            case LAZOABIERTO:
                printf(imprimirC,"Tipo: Lazo Abierto\n\r\0");
                break;
            case C_PI:
                printf(imprimirC,"Tipo: Proporcional-Integral\n\r\0");
                break;
            case TODONADA:
                printf(imprimirC,"Tipo: Todo o Nada\n\r\0");
                break;
        }
        if(activado){
            printf(imprimirC,"Error:      %.6f RPM\n\r\0",errVel*MOT2ENG);
            printf(imprimirC,"Tiempo de procesamiento maximo: %.6f ms\n\r\0",tabla_tiempo[1]*TMR2MS);
            printf(imprimirC,"Tiempo de procesamiento minimo: %.6f ms\n\r\0",tabla_tiempo[0]*TMR2MS);
        }
        mostrarInfo = 0;
    }
    //Mostrar información por el LCD
    lcd_gotoxy(1,1);
    lcd_putc(" Modo Velocidad ");
    lcd_gotoxy(1,2);
    printf(lcd_putc,"Ref=%.0f ",refVelOut);
    lcd_gotoxy(9,2);
    printf(lcd_putc,"Vel=%.0f ",velocidadOut);
}

void mostrarDatosVoltaje(void){
    velocidadOut = velocidad*MOT2ENG;                       //Velocidad angular del engranaje a mostrar
    if(mostrarInfo){                                        //Si se pidió mostrar información serialmente
        printf(imprimirC,"\n\rModo: Control de velocidad\n\r\0");
        printf(imprimirC,"Velocidad: %.6f RPM\n\r\0",velocidadOut);
        printf(imprimirC,"Voltaje: %.6f V \0",voltaje);
        if(modoActual==modoVoltPot){
            printf(imprimirC,"(por potenciometro)\n\r\0");
        }else{
            printf(imprimirC,"(por teclado)\n\r\0");
        }
        if(activado){
            printf(imprimirC,"Tiempo de procesamiento maximo: %.6f ms\n\r\0",tabla_tiempo[1]*TMR2MS);
            printf(imprimirC,"Tiempo de procesamiento minimo: %.6f ms\n\r\0",tabla_tiempo[0]*TMR2MS);
        }
        mostrarInfo = 0;
    }
    //Mostrar información por el LCD
    lcd_gotoxy(1,1);
    lcd_putc("  Modo Voltaje  ");
    lcd_gotoxy(1,2);
    printf(lcd_putc,"V=%.1f ",voltaje);
    lcd_gotoxy(9,2);
    printf(lcd_putc,"Vel=%.0f ",velocidadOut);
}

/***************************************************************
 * configuracion: inicializa el hardware del PIC. Configura el
 * oscilador interno, pines analógicos/digitales, USART, PWM3/4,
 * temporizadores (TMR0/1/2/4), ADC y módulos CLC para detección
 * de sentido y conteo de pulsos del encoder. Deja todos los
 * periféricos en estado conocido y deshabilita interrupciones.
 * Globales: registros de configuración, PORTC LEDs.
 * Llama: habilitarInterrupciones().
 ***************************************************************/
void configuracion(void){
   //Configuracion del oscilador
   OSCCON.SCS = 0b10;           //Oscilador interno
   OSCCON.IRCF = 0b1110;        //8MHz
   OSCCON.SPLLEN = 0;         //4x PLL es desabilitado (de lo contrario el reloj sería 34MHz)
   //Configuracion de pines
   ANSELA = 0b00000011;               //RA0 y RA1 analógicos, y RA4 digital
   TRISA = 0b00010011;                  //RA4 como entrada (channel A del encoder)
   TRISB = 0b00100001;                 //RB0 y RB5 (channel B del encoder) como entradas
   ANSELC = 0b00000000;                 //Puerto C modo digital
   TRISC = 0b10000000;                  //
   PORTC.LED1 = 0;
   PORTC.LED2 = 0;
   PORTC.LED3 = 0;
   PORTC.LED4 = 0;
   //Configuracion USART
   RXPPS = 0b00010111;			//RC7 como RX
   RC6PPS = 0b00010100;			//RC6 como TX
   EUSART.RC1STA.ADDEN = 0;     //Detección de dirección desabilitada
   EUSART.RC1STA.CREN = 1;      //Recividor habilitado
   EUSART.RC1STA.RX9 = 0;       //Recepción de 8 bits
   EUSART.RC1STA.SPEN = 1;      //Puerto serial habilitado
   EUSART.SP1BRG = 12;          //9600 baudios
   EUSART.TX1STA.BRGH = 0;      //Velocidad de transmición baja
   EUSART.TX1STA.SENDB = 0;     //Transmisión de interrupción de sincronización completada
   EUSART.TX1STA.SYNC = 0;      //Modo asíncrono
   EUSART.TX1STA.TXEN = 1;      //Transmisor habilitado
   EUSART.TX1STA.TX9 = 0;       //8 bits de transmición
   EUSART.BAUD1CON.ABDEN = 0;   //El modo de detección automática de baudios está desactivado
   EUSART.BAUD1CON.BRG16 = 0;   //Se utiliza un generador de velocidad en baudios de 8 bits
   EUSART.BAUD1CON.SCKP = 0;    //Transmitir datos no invertidos al pin TX/CK
   EUSART.BAUD1CON.WUE = 0;     //El receptor funciona normalmente
   //inicializacion de los pines RC1 y RC2
   RC1PPS = 0b00001110;                //RC1 al PWM3
   RC2PPS = 0b00001111;                //RC2 al PWM4
   //Configurar PWM3 (sentido antihorario) disminuye lectura
   PWMREG.PWM3.PWM3CON.PWM3EN = 0;     //El módulo PWM3 está deshabilitado
   PWMREG.PWM3.PWM3CON.PWM3POL = 0;    //La salida PWM3 está activo en alto
   PWMREG.PWM3.PWM3DCL = 0;               //DutyCycle de PWM3 es 0
   PWMREG.PWM3.PWM3DCH = 0;
   //Configurar PWM4 (sentido horario) aumenta lectura
   PWMREG.PWM4.PWM4CON.PWM4EN = 0;      //El módulo PWM4 está deshabilitado
   PWMREG.PWM4.PWM4CON.PWM4POL = 0;     //La salida PWM4 está activo en alto
   PWMREG.PWM4.PWM4DCL = 0;             //DutyCycle de PWM4 es 0
   PWMREG.PWM4.PWM4DCH = 0;
   CCPTMRS.C4TSEL = 0b00;                //PWM4 se basa en Timer2
   CCPTMRS.C3TSEL = 0b00;                //PWM3 se basa en Timer2
   PORTC.PORTC1 = 0;                    //pin de PWM3 en 0
   PORTC.PORTC2 = 0;                    //pin de PWM4 en 0
   //Configurar TMR1
   TMR1REG.T1CON.TMR1ON = 0;            //TMR1 deshabilitado
   TMR1REG.T1CON.TMR1CS = 0b00;         //Fuente de reloj: Fosc/4
   TMR1REG.T1CON.T1CKPS = 0b01;         //Prescaler 1:2
   TMR1REG.T1CON.T1OSCEN = 0;           //Circuito oscilatorio secundario deshabilitado
   TMR1REG.T1GCON.TMR1GE = 0;           //Cuenta del TMR1 no controlada por Gate
   TMR1REG.TMR1 = 0;                    //TMR1 iniciado en 0
   //Configurar TMR2
   TMR2REG.T2CON.T2CKPS = 0b00;        //Prescaler 1:1
   TMR2REG.T2CON.TMR2ON = 0;           //TMR2 desactivado
   TMR2REG.T2CON.T2OUTPS = 0b0000;     //Postscaler 1:1
   TMR2REG.PR2 = 0x65;                  //Frecuencia de PWM (19.6KHz)
   //Configuracion del ADC
   ADCREG.ADCON0.ADON = 1;               //Módulo ADC activado
   ADCREG.ADCON0.CHS = 0b00000;          //Selección del canal A0 
   ADCREG.ADCON1.ADPREF = 0b00;        //VREF+ está conectado a VDD
   ADCREG.ADCON1.ADNREF = 0;           //VREF-está conectado a VSS
   ADCREG.ADCON1.ADCS = 0b101;         //Frecuencia de conversión (FOSC/16)
   ADCREG.ADCON1.ADFM = 1;             //Justificado a la derecha
   ADCREG.ADCON2.TRIGSEL = 0b0000;     //ADC sin autoconversion
   //Configurar TMR4
   TMR4REG.T4CON.T4CKPS = 0b11;        //Prescaler 1:64
   TMR4REG.T4CON.TMR4ON = 1;           //TMR4 activado*
   TMR4REG.T4CON.T4OUTPS = 0b0011;     //Postscaler 1:4
   TMR4REG.PR4 = 156;                  //Muestreo cada 20.096 ms
   //Configurar TMR0
   OPTION_REG.PS = 0b000;              //Prescaler 1:1
   OPTION_REG.PSA = 1;                 //TMR0 sin prescaler
   OPTION_REG.TMR0SE = 0;              //Incremento en flanco de subida
   OPTION_REG.TMR0CS = 1;              //Reloj en pin T0CKI
   OPTION_REG.INTEDG = 0;              //Interrupcion externa por RB0 por flanco de bajada
   OPTION_REG.nWPUEN = 1;              //Resistencias pull-ups desabilitadas
   TMR0 = 0;
   T0CKIPPS = 0b00000010;              //RA2 como T0CK pin 
   //Configurar CLC1 (deteccion del sentido de giro del motor)
   CLCIN0PPS = 0b00000100;             //RA4 (channel A del encoder) es CLCIN0
   CLCIN2PPS = 0b00001101;             //RB5 (channel B del encoder) es CLCIN2
   //Configurar CLC4 (multiplicador de pulsos x2)
   CLC.CLC4.CLC4CON.LC4MODE = 0b001;   //La celda es OR-XOR
   CLC.CLC4.CLC4CON.LC4EN = 1;         //Celda 4 habilitada
   CLC.CLC4.CLC4POL.LC4G1POL = 0;      //La salida de la puerta 1 no está invertida.
   CLC.CLC4.CLC4POL.LC4G2POL = 0;      //La salida de la puerta 2 no está invertida.
   CLC.CLC4.CLC4POL.LC4G3POL = 0;      //La salida de la puerta 3 no está invertida.
   CLC.CLC4.CLC4POL.LC4G4POL = 0;      //La salida de la puerta 4 no está invertida.
   CLC.CLC4.CLC4POL.LC4POL = 0;        //La salida de la celda 4 no está invertida.
   CLC.CLC4.CLC4SEL0 = 0b00000000;     //CLCIN0 pin input es LC0D1T
   CLC.CLC4.CLC4SEL1 = 0b00000010;     //CLCIN2 pin input es LC0D2T 
   CLC.CLC4.CLC4GLS0 = 0b00000010;              //LC0D1T is gated into LCxG1
   CLC.CLC4.CLC4GLS2 = 0b00001000;              //LC0D2T is gated into LCxG3
   CLC.CLC4.CLC4GLS1 = 0b00000000;              //LCxG2 is 0
   CLC.CLC4.CLC4GLS3 = 0b00000000;              //LCxG4 is 0
   //Configurar CLC3 (memoria del pulso)
   CLC.CLC3.CLC3CON.LC3MODE = 0b101;   //La celda es D flip-flop R
   CLC.CLC3.CLC3CON.LC3EN = 1;         //Celda 3 habilitada
   CLC.CLC3.CLC3POL.LC3G1POL = 0;      //La salida de la puerta 1 no está invertida.
   CLC.CLC3.CLC3POL.LC3G2POL = 0;      //La salida de la puerta 2 no está invertida.
   CLC.CLC3.CLC3POL.LC3G3POL = 0;      //La salida de la puerta 3 no está invertida.
   CLC.CLC3.CLC3POL.LC3G4POL = 0;      //La salida de la puerta 4 no está invertida.
   CLC.CLC3.CLC3POL.LC3POL = 0;        //La salida de la celda 3 no está invertida.
   CLC.CLC3.CLC3SEL0 = 0b00000111;              //LC4_out de CLC4 es LC0D1T
   CLC.CLC3.CLC3SEL1 = 0b00011101;              //LFINTOSC (31KHz) es LC0D2T
   CLC.CLC3.CLC3GLS0 = 0b00001000;              //LC0D2T is gated into LCxG1
   CLC.CLC3.CLC3GLS1 = 0b00000010;              //LC0D1T is gated into LCxG2
   CLC.CLC3.CLC3GLS2 = 0b00000000;              //LCxG3 is 0
   CLC.CLC3.CLC3GLS3 = 0b00000000;              //LCxG4 is 0
   //Configurar CLC2 (detector de flancos)
   CLC.CLC2.CLC2CON.LC2MODE = 0b001;   //La celda es OR-XOR
   CLC.CLC2.CLC2CON.LC2EN = 1;         //Celda 3 habilitada
   CLC.CLC2.CLC2POL.LC2G1POL = 0;      //La salida de la puerta 1 no está invertida.
   CLC.CLC2.CLC2POL.LC2G2POL = 0;      //La salida de la puerta 2 no está invertida.
   CLC.CLC2.CLC2POL.LC2G3POL = 0;      //La salida de la puerta 3 no está invertida.
   CLC.CLC2.CLC2POL.LC2G4POL = 0;      //La salida de la puerta 4 no está invertida.
   CLC.CLC2.CLC2POL.LC2POL = 0;        //La salida de la celda 2 no está invertida.
   CLC.CLC2.CLC2SEL0 = 0b00000111;              //LC4_out de LC4 es LC0D1T
   CLC.CLC2.CLC2SEL1 = 0b00000110;              //LC3_out de LC3 es LC0D2T
   CLC.CLC2.CLC2GLS0 = 0b00000010;              //LC0D1T is gated into LCxG1
   CLC.CLC2.CLC2GLS1 = 0b00000000;              //LCxG2 is 0
   CLC.CLC2.CLC2GLS2 = 0b00001000;              //LC0D2T is gated into LCxG3
   CLC.CLC2.CLC2GLS3 = 0b00000000;              //LCxG4 is 0
   RA2PPS = 0b00000101;                //LC2_out de LC2 es RA2
   //Configurar CLC1 (detector de sentido de giro)
   CLC.CLC1.CLC1CON.LC1MODE = 0b101;    //La celda es D flip-flop R
   CLC.CLC1.CLC1CON.LC1EN = 1;          //Celda 1 habilitada
   CLC.CLC1.CLC1POL.LC1G1POL = 0;       //La salida de la puerta 1 no está invertida.
   CLC.CLC1.CLC1POL.LC1G2POL = 0;       //La salida de la puerta 2 no está invertida.
   CLC.CLC1.CLC1POL.LC1G3POL = 0;       //La salida de la puerta 3 no está invertida.
   CLC.CLC1.CLC1POL.LC1G4POL = 0;       //La salida de la puerta 4 no está invertida.
   CLC.CLC1.CLC1POL.LC1POL = 1;         //La salida de la celda 1 está invertida.
   CLC.CLC1.CLC1SEL0 = 0b00000000;      //CLCIN0 pin input es LC0D1T
   CLC.CLC1.CLC1SEL1 = 0b00000010;      //CLCIN2 pin input es LC0D2T 
   CLC.CLC1.CLC1GLS0 = 0b00000010;      //LC0D1T is gated into LCxG1
   CLC.CLC1.CLC1GLS1 = 0b00001000;      //LC0D2T is gated into LCxG2
   CLC.CLC1.CLC1GLS2 = 0b00000000;      //LCxG3 is 0
   CLC.CLC1.CLC1GLS3 = 0b00000000;      //LCxG4 is 0
   //Configurar interrupciones
   habilitarInterrupciones(0);          //Se deshabilitan las interrupciones
}


/***************************************************************
 * habilitarInterrupciones: activa o desactiva las interrupciones
 * globales y periféricas según el parámetro. Limpia flags de
 * interrupción externa, TMR4 y recepción UART, y habilita o
 * deshabilita sus respectivas fuentes.
 * Globales: INTCON, PIR, PIE.
 * Llama: ninguna.
 ***************************************************************/
void habilitarInterrupciones(int1 habilitar){
    INTCON.GIE = habilitar;                      //Habilitar interrupciones globales*
    INTCON.PEIE = habilitar;                     //Habilitar interrupciones por perifericos
    INTCON.INTF = 0;                             //Limpiar flag por interrupción externa
    INTCON.INTE = habilitar;                     //Habilitar interrupción externa por RB0
    PIR.PIR2.TMR4IF = 0;                         //Limpiar flag por match de TMR4
    PIE.PIE2.TMR4IE = habilitar;                 //Interrupcion por match de TMR4 
    PIR.PIR1.RCIF = 0;                           //Limpirar flag por recibir datos en RX
    PIE.PIE1.RCIE = habilitar;                   //Interrupción por recibir datos en RX 
}

/***************************************************************
 * limpiarPuertoSerie: vacía el buffer de recepción UART
 * leyendo todos los bytes pendientes mientras el flag RCIF
 * permanezca activo. Garantiza que no queden datos residuales
 * antes de procesar nuevos comandos.
 * Globales: leer, PIR.PIR1.RCIF, EUSART.RC1REG.
 * Llama: ninguna.
 ***************************************************************/
void limpiarPuertoSerie(void){
    while(PIR.PIR1.RCIF){                       //Si hay información en el puerto serie
        leer = EUSART.RC1REG;                   //Se lee dicho valor
    }
}

/***************************************************************
 * imprimir: envía por UART una cadena terminada en '\0'. Trans-
 * mite carácter por carácter y espera a que el registro TX esté
 * listo antes de continuar, garantizando envío secuencial.
 * Globales: EUSART.TX1REG, PIR.PIR1.TXIF.
 * Llama: ninguna.
 ***************************************************************/
void imprimir(char *mensaje){
   int i=0;
   while((mensaje[i]!=0)){              //Esperar hasta encontrar al caracter \0
      EUSART.TX1REG = mensaje[i];       //Enviar caracter por TX
      while(!PIR.PIR1.TXIF);            //Esperar hasta tarminar transmisión
      i++;
      }
}

/***************************************************************
 * imprimirC: envía un único carácter por UART. Escribe en el
 * registro TX y espera a que la transmisión finalice antes de
 * retornar, garantizando envío seguro.
 * Globales: EUSART.TX1REG, PIR.PIR1.TXIF.
 * Llama: ninguna.
 ***************************************************************/
void imprimirC(char mensaje){
   EUSART.TX1REG = mensaje;       //Enviar caracter por TX
   while(!PIR.PIR1.TXIF);            //Esperar hasta tarminar transmisión
}

/***************************************************************
 * leer_adc: realiza una conversión ADC en RA0 o RA1 según el
 * canal indicado. Selecciona el canal, espera el tiempo de
 * adquisición, inicia la conversión y retorna el resultado de
 * 10 bits del registro ADRES.
 * Globales: ADCREG.ADCON0, ADCREG.ADRES.
 * Llama: delay_us().
 ***************************************************************/
int16 leer_adc(int1 channel){
    if(channel){
       ADCREG.ADCON0.CHS = 0b00001;       //Convercion ADC por el canal RA1
    }else{
        ADCREG.ADCON0.CHS = 0b00000;      //Convercion ADC por el canal RA0
    }
    delay_us(30);
    ADCREG.ADCON0.GOnDone = 1;            //Inicia conversión (GO/DONE = 1)
    while(ADCREG.ADCON0.GOnDone);         //Esperar hasta que la conversión esté terminada
    return ADCREG.ADRES;                //Enviar resultado de la conversión ADC
}

/***************************************************************
 * controlarMotor: genera el DutyCycle y el sentido de giro en
 * función de la acción de control. Limita la acción a un máximo
 * equivalente a 408 cuentas y aplica un offset mínimo. Selecciona
 * PWM horario o antihorario según el signo; si la acción es cero,
 * apaga ambos PWM.
 * Globales: ninguna directa.
 * Llama: setPWM(), turnOffPWM().
 ***************************************************************/
void controlarMotor(float accion, int1 truncado){
    unsigned int16 dc = 0;
    if(accion>0){                               //Determinar sentido de giro según el signo de la acción   
        if(accion>=PCT_DUTY_TRUNCADO_MAX){
           dc = DUTY_MAX;                            //DutyCycle máximo
        }else{
            if(truncado){
                accion += DUTY_MIN_ARRANQUE;
            }
            dc = accion*PCT_TO_DUTY;      //Se calcula el DutyCycle
        }
        setPWM(1, dc);                          //Comando de movimiento en sentido horario
    }else if(accion<0){
        accion = -accion;                       //Convertir acción en positivo
        if(accion>=PCT_DUTY_TRUNCADO_MAX){
           dc = DUTY_MAX;                            //DutyCycle máximo
        }else{
            if(truncado){
                accion += DUTY_MIN_ARRANQUE;
            }
            dc = accion*PCT_TO_DUTY;      //Se calcula el DutyCycle
        }
        setPWM(0, dc);                          //Comando de movimiento en sentido antihorario
    }else{
        turnOffPWM();                           //Detener acción de control en motor
    }
}

/***************************************************************
 * setPWM: activa Timer2 y selecciona el PWM según el sentido de
 * giro. Habilita PWM4 para giro horario y PWM3 para antihorario,
 * cargando el DutyCycle en sus registros alto y bajo. Asegura que
 * el canal opuesto quede apagado antes de actualizar valores.
 * Globales: registros PWMREG, PORTC, TMR2REG.
 * Llama: ninguna.
 ***************************************************************/
void setPWM(int1 dir, int16 dc){
    TMR2REG.T2CON.TMR2ON = 1;                   //Encender frecuencia de PWM
    if(dir){//(sentido horario) aumenta lectura
        PWMREG.PWM3.PWM3CON.PWM3EN = 0;         //PWM3 off
        PORTC.PORTC1 = 0;
        PWMREG.PWM4.PWM4CON.PWM4EN = 1;         //PWM4 on
        PWMREG.PWM4.PWM4DCH = dc>>2;            //Cargar MSB de DutyCycle
        PWMREG.PWM4.PWM4DCL = dc;               //Cargar LSB de DutyCycle
        //sentido = 1;
        //PORTC.LED3 = 0;
    }else{//(sentido antihorario) disminuye lectura
        PWMREG.PWM4.PWM4CON.PWM4EN = 0;         //PWM4 off
        PORTC.PORTC2 = 0;
        PWMREG.PWM3.PWM3CON.PWM3EN = 1;         //PWM3 on
        PWMREG.PWM3.PWM3DCH = dc>>2;            //Cargar MSB de DutyCycle
        PWMREG.PWM3.PWM3DCL = dc;               //Cargar LSB de DutyCycle
        //sentido = 0;
        //PORTC.LED3 = 1;
    }
}

/***************************************************************
 * turnOffPWM: detiene completamente la generación PWM. Apaga
 * Timer2, deshabilita PWM3 y PWM4, limpia sus registros de
 * DutyCycle y fuerza ambas salidas a nivel bajo para garantizar
 * que el motor quede sin excitación.
 * Globales: TMR2REG, PWMREG, PORTC.
 * Llama: ninguna.
 ***************************************************************/
void turnOffPWM(void){
    TMR2REG.T2CON.TMR2ON = 0;           //Apagar frecuencia de PWM
    PWMREG.PWM3.PWM3CON.PWM3EN = 0;     //PWM3 off
    PWMREG.PWM3.PWM3DCL = 0;            //Limpirar MSB de DutyCycle del PWM3
    PWMREG.PWM3.PWM3DCH = 0;            //Limpirar LSB de DutyCycle del PWM3
    PWMREG.PWM4.PWM4CON.PWM4EN = 0;     //PWM4 off
    PWMREG.PWM4.PWM4DCL = 0;            //Limpirar MSB de DutyCycle del PWM4
    PWMREG.PWM4.PWM4DCH = 0;            //Limpirar LSB de DutyCycle del PWM4
    PORTC.PORTC1 = 0;                   //Poner a nivel bajo la salida del PWM3
    PORTC.PORTC2 = 0;                   //Poner a nivel bajo la salida del PWM4
}

/***************************************************************
 * desplazarTabla: desplaza hacia la derecha los elementos de un
 * arreglo de tamaño n, copiando cada valor en la posición
 * siguiente. Inserta el nuevo valor nv en la posición 0.
 * Útil para implementar ventanas deslizantes o filtros.
 * Globales: ninguna.
 * Llama: ninguna.
 ***************************************************************/
void desplazarTabla(float *t,float nv,int n){
    for(int i=n-1;i>0;i--){
        t[i]=t[i-1];
    }
    t[0]=nv;
}

/***************************************************************
 * desplazarTabla16: desplaza hacia la derecha los elementos de
 * un arreglo de enteros de 16 bits, copiando cada valor en la
 * posición siguiente. Inserta el nuevo valor nv en la posición 0.
 * Útil para buffers de historial, filtros o ventanas móviles.
 * Globales: ninguna.
 * Llama: ninguna.
 ***************************************************************/
void desplazarTabla16(int16 *t,int16 nv,int n){
    for(int i=n-1;i>0;i--){
        t[i]=t[i-1];
    }
    t[0]=nv;
}

/***************************************************************
 * productoPunto: calcula el producto punto entre dos vectores
 * de tamaño n y devuelve la suma resultante. Aplica saturación
 * en el rango [-80, 80] para limitar la acción final, útil en
 * controladores discretos o filtros FIR.
 * Globales: ninguna.
 * Llama: ninguna.
 ***************************************************************/
float productoPunto(float *t1,float *t2,int n){
    float sum = 0;
    for(int i=0;i<n;i++){
        sum += t1[i]*t2[i];
    }
    if(sum<-PCT_DUTY_TRUNCADO_MAX){
        sum=-PCT_DUTY_TRUNCADO_MAX;
    }else if(sum>PCT_DUTY_TRUNCADO_MAX){
        sum=PCT_DUTY_TRUNCADO_MAX;
    }
    return sum;
}

/***************************************************************
 * es_flotante: verifica si una cadena representa un número
 * flotante válido. Acepta signo negativo inicial, dígitos y un
 * único punto decimal. Rechaza cadenas vacías, solo "-", o
 * cualquier carácter no numérico.
 * Globales: ninguna.
 * Llama: ninguna.
 ***************************************************************/
int es_flotante(char *s) {
    int tiene_punto = 0;
    if(*s == '\0'){
        return 0;   // cadena vacía no es válida
    }
    if(*s == '-') { // Aceptar signo negativo al inicio
        s++;
        if(*s == '\0') 
            return 0;   // "-" solo no es válido
    }
    while(*s) {
        if(*s >= '0' && *s <= '9') {
        }
        else if(*s == '.') {
            if(tiene_punto){
                return 0;   // ya había un punto antes
            }
            tiene_punto = 1;
        }
        else {
            return 0;       // cualquier otro carácter invalida
        }
        s++;
    }
    return 1;
}

/***************************************************************
 * mensajeInicial: imprime por UART el listado completo de
 * comandos disponibles para el usuario. Incluye modos de control,
 * formas de asignar setpoints, consulta y modificación de
 * ganancias, opciones de operación y utilidades adicionales.
 * Sirve como guía inicial al arrancar el sistema.
 * Globales: ninguna directa.
 * Llama: printf(imprimirC).
 ***************************************************************/
void mensajeInicial(void){
    printf(imprimirC,"\n\rInstrucciones de comandos:\n\r\0");
    printf(imprimirC,"- POS=POT: Setpoint de posicion con potenciometro.\n\r\0");
    printf(imprimirC,"- VEL=POT: Setpoint de velocidad con potenciometro.\n\r\0");
    printf(imprimirC,"- VOLT=POT: Control por voltaje con potenciometro.\n\r\0");
    printf(imprimirC,"- POS=\'numero\': Setpoint de posicion por valor numerico introducido [-180,180].\n\r\0");
    printf(imprimirC,"- VEL=\'numero\': Setpoint de velocidad por valor numerico introducido [-150,150].\n\r\0");
    printf(imprimirC,"- VOLT=\'numero\': Voltaje por valor numerico introducido [-12,12].\n\r\0");
    printf(imprimirC,"- PARAMS: Para mostrar los valores de los parametros disponibles del controlador: \n\r\'Kp_vel\', \'Ki_vel\', \'Kp_pos\' y \'DC\'.\n\r\0");
    printf(imprimirC,"Cambie el valor de la ganancia escribiendo su nombre y asignandole un nuevo valor. EJM: Kp_pos=38.1\n\r\0");
    printf(imprimirC,"- INFO: Para mostrar los valores de control: \n\rModo, tipo, setpoint, variable de control, tiempo de procesamiento maximo y minimo.\n\r\0");
    printf(imprimirC,"- ON: Para encender el controlador.\n\r\0");
    printf(imprimirC,"- OFF: Para apagar el controlador.\n\r\0");
    printf(imprimirC,"- PAUSE: Para pausar la acción de control.\n\r\0");
    printf(imprimirC,"- PAUSE=\'numero\': Para pausar la acción de control en un intervalo de tiempo en ms [0,60000].\n\r\0");
    printf(imprimirC,"- OPTIONS: Para mostrar los tipos de control disponibles:.\n\r\0");
    printf(imprimirC,"Para posición: Cascade (Cascada - por defecto), P (proporcional), TN (todo o nada).\n\r\0");
    printf(imprimirC,"Para velocidad: PI (Proporcional Integral - por defecto), LA (Lazo Abierto), TN (todo o nada).\n\r\0");
    printf(imprimirC,"- SPATH: Activa el camino mas corto en posicion.\n\r\0");
    printf(imprimirC,"- NSPATH: Desactiva el camino mas corto en posicion.\n\r\0");
    printf(imprimirC,"\n\r**********************************************************************************************************************\n\r\0");
    printf(imprimirC,"**********************************************************************************************************************\n\r\0");
}

/***************************************************************
 * mostrarDatosOff: presenta el estado ?control apagado? tanto
 * por UART como en la LCD. Si se solicitó información serial,
 * imprime el modo actual y limpia la bandera. En pantalla muestra
 * el rótulo de modo Off y borra la segunda línea.
 * Globales: mostrarInfo.
 * Llama: printf(imprimirC), lcd_gotoxy(), lcd_putc().
 ***************************************************************/
void mostrarDatosOff(void){
    if(mostrarInfo){                                        //Si se pidió mostrar información serialmente
        printf(imprimirC,"\n\rModo: Control apagado\n\r\0");
        mostrarInfo = 0;
    }
    lcd_gotoxy(1,1);
    lcd_putc("    Modo Off    ");
    lcd_gotoxy(1,2);
    lcd_putc("                ");
}

/***************************************************************
 * main: inicializa hardware, LCD y variables, muestra el mensaje
 * inicial y habilita interrupciones. En el bucle principal gestiona
 * comandos recibidos por UART, actualiza la acción de control,
 * envía datos a MATLAB si corresponde y muestra en LCD el modo
 * activo. También atiende errores OERR reiniciando el receptor.
 * Globales: múltiples (modoActual, update, activado, etc.).
 * Llama: configuracion(), lcd_init(), mensajeInicial(),
 * habilitarInterrupciones(), ejecutarOrden(), mostrarDatos*().
 ***************************************************************/
int main() {
    configuracion();                                        //Configuración inicial
    lcd_init();                                             //Configuración de la LCD
    inicializarPotenciometrosVirtuales();
    delay_ms(20);
    limpiarPuertoSerie();                                   //Se limpia el puerto serie
    mensajeInicial();                                       //Se imprime el mensaje inicial
    habilitarInterrupciones(1);                             //Se habilitan las interrupciones
    while(1){
        if(actualizacionModo){                              //Si hubo el ingreso de un comando serial
            PIE.PIE1.RCIE = 0;                              //Se deshabilitan las interrupciones por recepcion RX
            INTCON.INTE = 0;                                //Se deshabilitan las interrupciones externas
            ejecutarOrden();                                //Se analiza y/o ejecuta el comando recibido
            limpiarPuertoSerie();                           //Se limpia el puerto serie
            PIR.PIR1.RCIF = 0;                              //Se limpia el flag por recepción RX
            PIE.PIE1.RCIE = 1;                              //Se habilitan las interrupciones por recepcion RX
            INTCON.INTF = 0;                                //Se limpia el flag por interrupción externa
            INTCON.INTE = 1;                                //Se habilitan las interrupciones externas
            actualizacionModo = 0;
        }
        if(pausarConDelay){
            printf(imprimirC,"\n\rControl pausado.\n\r\0");
            delay_ms(tiempoDelay);
            pausarConDelay = 0;
            activado = 1;
            printf(imprimirC,"\n\rControl reanudado.\n\r\0");
        }
        if(update){                                         //Si hubo una actualización de la accion de control del motor
            if(activado){
                actualizarTablaVelocidad();
            }
            posOut = posicion-ANGULO_MAX_GRADOS;                        //Posicion a mostrar
            if(modoEnvio == matlab){                        //Si está en modo comunicación con MATLAB se envian constantemente las actualizaciones de la posicion y velocidad del motor
                printf(imprimirC,"%.1f,%.1f\r\0",posOut,velocidad);
            }
            if((modoActual==modoPosPot)||(modoActual==modoPosCmd)){     //Se muestra en la LCD el modo de control actual, la variable de control y la referencia
                mostrarDatosPosicion();
            }else if((modoActual==modoVelPot)||(modoActual==modoVelCmd)){
                mostrarDatosVelocidad();
            }else if((modoActual==modoVoltPot)||(modoActual==modoVoltCmd)){
                mostrarDatosVoltaje();
            }else{
                mostrarDatosOff();
            }
            update=0;
        }
        if(EUSART.RC1STA.OERR){                             //Si hubo un error de recepción se recetea el módulo EUSART
            EUSART.RC1STA.CREN = 0;
            EUSART.RC1STA.CREN = 1;
            indexCadena = 0;
        }
    }
    return 0;
}