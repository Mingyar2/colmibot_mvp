/* Control diferencial COLMIBOT: recibe "v,w" por serial y aplica PWM.
   Pines y sentido confirmados por Vic con las ruedas en el aire, 2026-12-07.
   TOF frontal opcional: confirmar pines y poner TOF_HABILITADO=true antes de cargar. */

#define LMOT_DIR 14
#define LMOT_PWM 27
#define RMOT_DIR 26
#define RMOT_PWM 25

#define TOF_HABILITADO false
#define TOF_SDA -1
#define TOF_SCL -1
#define TOF_XSHUT -1
#define TOF_DIRECCION 0x29

#if TOF_HABILITADO
  #if TOF_SDA < 0 || TOF_SCL < 0
    #error "Confirma TOF_SDA y TOF_SCL antes de habilitar el sensor"
  #endif
  #include <Wire.h>
  #include <Adafruit_VL53L0X.h>
#endif

const float SEPARACION_RUEDAS = 0.22;
const float VELOCIDAD_LINEAL_MAXIMA = 0.5;
const float VELOCIDAD_ANGULAR_MAXIMA = 2.0 * VELOCIDAD_LINEAL_MAXIMA / SEPARACION_RUEDAS;
const unsigned long CADUCIDAD_COMANDO_MS = 500;
const size_t LONGITUD_MAXIMA_TRAMA = 64;
const size_t MAX_BYTES_POR_CICLO = 96;

String entrada;
bool descartarLinea = false;
bool motoresDetenidos = true;
unsigned long ultimoComandoMs = 0;

#if TOF_HABILITADO
Adafruit_VL53L0X tof;
bool tofListo = false;
int ultimaDistanciaMm = -1;
unsigned long ultimoEnvioTofMs = 0;
#endif

void detenerMotores() {
  analogWrite(LMOT_PWM, 0);
  analogWrite(RMOT_PWM, 0);
  motoresDetenidos = true;
}

void moverRobot(float velocidadLineal, float velocidadAngular) {
  velocidadLineal = constrain(velocidadLineal, -VELOCIDAD_LINEAL_MAXIMA, VELOCIDAD_LINEAL_MAXIMA);
  velocidadAngular = constrain(velocidadAngular, -VELOCIDAD_ANGULAR_MAXIMA, VELOCIDAD_ANGULAR_MAXIMA);
  float izquierda = velocidadLineal - (SEPARACION_RUEDAS / 2.0) * velocidadAngular;
  float derecha = velocidadLineal + (SEPARACION_RUEDAS / 2.0) * velocidadAngular;
  float mayor = max(abs(izquierda), abs(derecha));

  if (mayor > VELOCIDAD_LINEAL_MAXIMA) {
    float escala = VELOCIDAD_LINEAL_MAXIMA / mayor;
    izquierda *= escala;
    derecha *= escala;
  }

  int pwmIzquierda = constrain((int)(izquierda / VELOCIDAD_LINEAL_MAXIMA * 255.0), -255, 255);
  int pwmDerecha = constrain((int)(derecha / VELOCIDAD_LINEAL_MAXIMA * 255.0), -255, 255);
  digitalWrite(LMOT_DIR, pwmIzquierda >= 0 ? LOW : HIGH);
  digitalWrite(RMOT_DIR, pwmDerecha >= 0 ? LOW : HIGH);
  analogWrite(LMOT_PWM, abs(pwmIzquierda));
  analogWrite(RMOT_PWM, abs(pwmDerecha));
  motoresDetenidos = pwmIzquierda == 0 && pwmDerecha == 0;
}

void procesarTrama(String datos) {
  datos.trim();
  if (datos.equalsIgnoreCase("STOP")) {
    detenerMotores();
    ultimoComandoMs = millis();
    return;
  }

  float v;
  float w;
  char extra;
  if (sscanf(datos.c_str(), "%f,%f %c", &v, &w, &extra) != 2 || !isfinite(v) || !isfinite(w)) {
    detenerMotores();
    return;
  }
  moverRobot(v, w);
  ultimoComandoMs = millis();
}

void configurarTof() {
#if TOF_HABILITADO
  Wire.begin(TOF_SDA, TOF_SCL);
  if (TOF_XSHUT >= 0) {
    pinMode(TOF_XSHUT, OUTPUT);
    digitalWrite(TOF_XSHUT, HIGH);
    delay(10);
  }
  tofListo = tof.begin(TOF_DIRECCION, false, &Wire);
  if (tofListo) {
    tof.startRangeContinuous(50);
  }
#endif
}

void actualizarTof() {
#if TOF_HABILITADO
  if (tofListo && tof.isRangeComplete()) {
    uint16_t distancia = tof.readRangeResult();
    uint8_t estado = tof.readRangeStatus();
    ultimaDistanciaMm = estado == 0 && distancia >= 30 && distancia <= 2000 ? distancia : -1;
  }
  if (millis() - ultimoEnvioTofMs >= 100) {
    Serial.printf("TOF,%d\n", tofListo ? ultimaDistanciaMm : -1);
    ultimoEnvioTofMs = millis();
  }
#endif
}

void setup() {
  pinMode(LMOT_DIR, OUTPUT);
  pinMode(LMOT_PWM, OUTPUT);
  pinMode(RMOT_DIR, OUTPUT);
  pinMode(RMOT_PWM, OUTPUT);
  detenerMotores();
  Serial.begin(115200);
  configurarTof();
  ultimoComandoMs = millis();
}

void loop() {
  size_t bytesLeidos = 0;
  while (Serial.available() && bytesLeidos < MAX_BYTES_POR_CICLO) {
    char c = Serial.read();
    bytesLeidos++;
    if (c == '\n') {
      if (!descartarLinea) {
        procesarTrama(entrada);
      }
      entrada = "";
      descartarLinea = false;
    } else if (!descartarLinea) {
      if (entrada.length() < LONGITUD_MAXIMA_TRAMA) {
        entrada += c;
      } else {
        entrada = "";
        descartarLinea = true;
        detenerMotores();
      }
    }
  }

  actualizarTof();
  if (!motoresDetenidos && millis() - ultimoComandoMs >= CADUCIDAD_COMANDO_MS) {
    detenerMotores();
  }
}
