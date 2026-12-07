/* Control diferencial COLMIBOT: recibe "v,w" por serial y aplica PWM.
   Pines proporcionados con el programa original; confirmar contra el mapa del robot. */

#define LMOT_DIR 33
#define LMOT_PWM 32
#define RMOT_DIR 26
#define RMOT_PWM 25

const float SEPARACION_RUEDAS = 0.22;
const float VELOCIDAD_MAXIMA = 0.5;
const unsigned long CADUCIDAD_COMANDO_MS = 500;
const size_t LONGITUD_MAXIMA_TRAMA = 64;

String entrada;
bool descartarLinea = false;
bool motoresDetenidos = true;
unsigned long ultimoComandoMs = 0;

void detenerMotores() {
  analogWrite(LMOT_PWM, 0);
  analogWrite(RMOT_PWM, 0);
  motoresDetenidos = true;
}

void moverRobot(float velocidadLineal, float velocidadAngular) {
  float izquierda = velocidadLineal - (SEPARACION_RUEDAS / 2.0) * velocidadAngular;
  float derecha = velocidadLineal + (SEPARACION_RUEDAS / 2.0) * velocidadAngular;
  float mayor = max(abs(izquierda), abs(derecha));

  if (mayor > VELOCIDAD_MAXIMA) {
    float escala = VELOCIDAD_MAXIMA / mayor;
    izquierda *= escala;
    derecha *= escala;
  }

  int pwmIzquierda = (int)(izquierda / VELOCIDAD_MAXIMA * 255.0);
  int pwmDerecha = (int)(derecha / VELOCIDAD_MAXIMA * 255.0);
  digitalWrite(LMOT_DIR, pwmIzquierda >= 0 ? HIGH : LOW);
  digitalWrite(RMOT_DIR, pwmDerecha >= 0 ? HIGH : LOW);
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
    return;
  }
  moverRobot(v, w);
  ultimoComandoMs = millis();
}

void setup() {
  pinMode(LMOT_DIR, OUTPUT);
  pinMode(LMOT_PWM, OUTPUT);
  pinMode(RMOT_DIR, OUTPUT);
  pinMode(RMOT_PWM, OUTPUT);
  detenerMotores();
  Serial.begin(115200);
  ultimoComandoMs = millis();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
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
      }
    }
  }

  if (!motoresDetenidos && millis() - ultimoComandoMs >= CADUCIDAD_COMANDO_MS) {
    detenerMotores();
  }
}
