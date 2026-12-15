/*
  마주초롱등 — 소리 반응형 전등 (v7)
  ------------------------------------------------------------
  웹사이트 Arduino Logic 표와 같은 판단 로직:

    상황       조건                                   밝기 변화              시간
    대화       목소리 크기 >= 대화 기준                조금씩 올라감          약 3초에 최대
    대화 유지  대화 뒤 '대화 기준'보다 낮아짐           밝기 그대로 유지       4초
    침묵       유지 시간(4초)이 지나도 조용함           은은한 빛까지 내려감    3초 (IDLE_LEVEL 유지)
    갈등       목소리 크기 >= 갈등 기준이 1초 이상      즉시 0                즉시
               또는 아주 큰 소리(BLAST_TH 이상) 한 번   즉시 0                즉시
             (언성이 이어지는 동안은 계속 꺼진 채)

  웹사이트 연결
    시리얼로 내보내는 vol(0~100)을 웹사이트 Interaction 화면이 그대로 받아
    '현재 데시벨'(약 30~90dB 눈금), 게이지, 3D 전등 밝기를 실시간으로 보여준다.
    (크롬/엣지에서 '아두이노 연결' 버튼 → 포트 선택. 아두이노 IDE의 시리얼 모니터는 닫아둘 것)

  배선 (부품이 다르면 핀 번호만 바꾸면 된다)
    사운드 센서 모듈 (MAX9814 / MAX4466 / KY-038 등)의 아날로그 출력(OUT 또는 AO) → A0
                     VCC → 5V,  GND → GND
    LED: PWM 핀 9
      - LED 1~2개(5mm): 9번 → 220Ω 저항 → LED(+) , LED(-) → GND
      - 12V LED 바/스트립: 9번 → 로직레벨 MOSFET(IRLZ44N 등) 게이트(100Ω),
        게이트-GND 10kΩ, 드레인 → LED(-), LED(+) → 12V, 12V GND와 아두이노 GND 연결

  쓰는 법
    1) 업로드(또는 리셋) 후 3초 동안은 조용히 둔다. 이때 '조용할 때 가장 큰 소리'를 재서
       그보다 작은 소리는 모두 0으로 친다. (불이 희미하게 깜빡이는 동안)
    2) 시리얼 모니터/플로터 속도를 115200 으로 맞춘다.
    3) 평소 대화가 TALK_TH(25)를 넘고, 큰 소리만 CONFLICT_TH(80)를 넘도록
       LOUD_SPAN 을 조절한다. 말해도 vol 이 잘 안 오르면 LOUD_SPAN 을 줄이고,
       작은 소리에도 너무 오르면 늘린다.

  v7 고친 점
    - 웹사이트가 포트를 열면 아두이노가 다시 시작하며 3초 동안 '조용한 소리'를 잰다. 이때 말을 하거나
      주변이 시끄러우면 0점(floor)이 너무 높게 잡혀 vol 이 계속 0 이었다.
      → 0점을 v6보다 낮게 잡고(평균 + 최댓값과의 차이의 절반), 이후에도 조용할 때마다 0점을 천천히
        다시 맞춘다(너무 높게 잡혔으면 내려오고, 주변이 시끄러워지면 조금씩 올라간다).
    - 시리얼 한 줄에 floor 값도 같이 보낸다. 플로터에서 p2p 선이 floor 선을 넘어야 소리로 친다.

  v6 고친 점
    - 조용하거나 대화 기준보다 작은 소리일 때도 완전히 꺼지지 않고 은은한 빛(IDLE_LEVEL, 12%)을 켜둔다.
      갈등일 때만 완전히 0으로 꺼지고, 언성이 그치면 은은한 빛으로 천천히 돌아온다.

  v5 고친 점
    - 대화 기준 TALK_TH 를 40 → 25 로 낮췄다 (웹사이트 표시로 약 54dB → 45dB).

  v4 고친 점
    - 감마 2.2 때문에 밝기 0~30% 구간이 거의 안 보여서, 대화를 시작해도 1초 넘게 깜깜했다.
      → 감마를 1.6으로 낮추고, 대화가 시작되면 바로 START_LEVEL(20%)부터 켜지게 했다.
      최대 밝기까지 약 3초인 건 그대로.

  v2 고친 점
    - 센서(MAX9814 등)는 조용해도 p2p 가 100~200 정도로 출렁인다. v1 은 '평균+4'를 0점으로
      잡고 로그 눈금을 써서, 조용할 때의 작은 출렁임도 vol 40~60 으로 읽혀 불이 계속 켜졌다.
    - 이제 0점은 '조용할 때 측정된 최댓값 + 여유'이고, 눈금은 완만한 제곱근 곡선이다.
    - 0.15초 정도로 값을 부드럽게 해서 순간 튐에 반응하지 않는다.
*/

// ---------- 핀 ----------
const int MIC_PIN = A0;
const int LED_PIN = 9;          // PWM 가능한 핀 (우노: 3, 5, 6, 9, 10, 11)

// ---------- 기준값 (0~100, 웹 데모와 같은 눈금) ----------
float TALK_TH     = 25;         // 대화 기준 (v5: 40 → 25, 보통 목소리에도 켜지게)
float CONFLICT_TH = 80;         // 갈등 기준 (1초 이상 이어질 때)
float BLAST_TH    = 95;         // 아주 큰 소리 기준 (한 번만 넘어도 바로 꺼짐)
float GAIN        = 1.0;        // 센서가 둔하면 올리고, 예민하면 내린다

// ---------- 시간 (초) — 웹사이트 timing 토큰과 같은 값 ----------
const float UP_S   = 3.0;       // 0 → 최대까지 밝아지는 시간
const float KEEP_S = 4.0;       // 대화가 끊겨도 밝기를 유지하는 시간
const float DOWN_S = 3.0;       // 최대 → 0까지 어두워지는 시간
const float HOLD_S = 1.0;       // 갈등으로 판단하기까지 큰 소리가 이어지는 시간
const float IDLE_LEVEL  = 0.12; // 조용할 때 켜두는 은은한 빛 (0이면 완전히 꺼짐)
const float START_LEVEL = 0.2;  // 대화가 시작되면 바로 이 밝기부터 (0이면 v3처럼 0에서 천천히)
const float GAMMA = 1.6;        // 클수록 어두운 구간이 길어진다 (사람 눈 보정)

// ---------- 측정 ----------
const unsigned long WINDOW_MS = 50;   // 이 시간 동안의 최대-최소 폭을 소리 크기로 쓴다
const float GAP_S = 0.15;             // 큰 소리 사이 아주 짧은 끊김(숨, 음절)은 이어진 것으로 본다
float noiseFloor = 0;                 // 0점: 조용할 때의 폭 + 여유 (시작할 때 재고, 이후 조용할 때 천천히 다시 맞춘다)
float quietAvg = 0;                   // 조용할 때 폭의 평균 (계속 갱신)
const int FLOOR_MARGIN = 10;          // 0점 여유
float LOUD_SPAN = 400;                // 0점보다 이만큼 크면 vol 100 (센서와 공간에 맞춰 조절)
const float SMOOTH = 0.35;            // 0~1, 작을수록 부드럽다 (50ms마다 이 비율만큼 새 값 반영)
float env = 0;                        // 부드럽게 한 소리 폭

// ---------- 상태 ----------
enum State { SILENT, TALK, KEEP, CONFLICT };
State state = SILENT;
float level = 0;        // 밝기 0.0 ~ 1.0
float keepLeft = 0;     // 남은 유지 시간
float loud = 0;         // 갈등 기준 이상이 이어진 시간
float quietGap = 0;     // 갈등 판단 중 잠깐 조용했던 시간
unsigned long lastMs = 0;

// 50ms 동안 센서 값을 읽어 최대-최소 폭을 돌려준다
int readPeakToPeak() {
  int lo = 1023, hi = 0;
  unsigned long start = millis();
  while (millis() - start < WINDOW_MS) {
    int v = analogRead(MIC_PIN);
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  return hi - lo;
}

// 부드럽게 한 폭 → 0~100 소리 크기
float toVolume(float e) {
  float a = (e - noiseFloor) * GAIN;
  if (a <= 0) return 0;
  float v = 100.0 * sqrt(a / LOUD_SPAN);   // 제곱근 곡선: 작은 소리는 덜, 큰 소리는 충분히
  return constrain(v, 0, 100);
}

void calibrate() {
  int quietMax = 0;
  long sum = 0;
  const int n = 60;                       // 60 × 50ms = 3초
  for (int i = 0; i < n; i++) {
    int p = readPeakToPeak();
    sum += p;
    if (i >= 4 && p > quietMax) quietMax = p;     // 켜진 직후 0.2초는 버린다
    analogWrite(LED_PIN, (i % 10 < 5) ? 8 : 0);   // 측정 중 살짝 깜빡임
  }
  // 조용할 때의 출렁임은 부드럽게 하면 최댓값보다 낮아지므로, 평균과 최댓값 사이 위쪽을 0점으로
  int avg = sum / n;
  noiseFloor = avg + (quietMax - avg) * 0.5 + FLOOR_MARGIN;
  quietAvg = avg;
  env = avg;
  analogWrite(LED_PIN, 0);
  Serial.print("# calibrated  avg:"); Serial.print(avg);
  Serial.print("  quietMax:"); Serial.print(quietMax);
  Serial.print("  floor:"); Serial.println(noiseFloor);
}

// 사람 눈에 고르게 밝아지도록 감마 보정 후 PWM 출력
void writeLight(float x) {
  float g = pow(constrain(x, 0, 1), GAMMA);
  analogWrite(LED_PIN, (int)(g * 255 + 0.5));
}

// 웹 데모의 step(dt)와 같은 판단
void step(float vol, float volNow, float dt) {
  // 아주 큰 소리: 부드럽게 하기 전 값(volNow)이 한 번만 넘어도 즉시 0
  if (volNow >= BLAST_TH) { state = CONFLICT; level = 0; keepLeft = 0; loud = HOLD_S; quietGap = 0; return; }

  // 갈등: 갈등 기준 이상이 1초 이상 이어지면 즉시 0
  if (vol >= CONFLICT_TH) { loud += dt; quietGap = 0; }
  else {
    quietGap += dt;
    if (quietGap > GAP_S) loud = 0;
  }
  if (loud >= HOLD_S) { state = CONFLICT; level = 0; keepLeft = 0; return; }

  // 언성이 이어지는 동안은 꺼진 채로
  if (state == CONFLICT && (vol >= CONFLICT_TH || quietGap <= GAP_S)) { level = 0; return; }

  if (vol >= TALK_TH) {                         // 대화: 약 3초에 최대
    state = TALK;
    keepLeft = KEEP_S;
    if (level < START_LEVEL) level = START_LEVEL;   // 말을 시작하면 바로 보이게
    level = min(1.0, level + dt / UP_S);
  } else if (keepLeft > 0) {                    // 대화 유지: 4초 동안 그대로
    state = KEEP;
    keepLeft -= dt;
  } else {                                      // 침묵: 3초에 걸쳐 은은한 빛(IDLE_LEVEL)까지
    state = SILENT;
    if (level > IDLE_LEVEL) level = max(IDLE_LEVEL, level - dt / DOWN_S);
    else                    level = min(IDLE_LEVEL, level + dt / UP_S);   // 갈등으로 꺼진 뒤엔 천천히 은은한 빛으로
  }
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);
  calibrate();
  level = IDLE_LEVEL;                     // 준비가 끝나면 은은한 빛으로 시작
  lastMs = millis();
}

void loop() {
  int p2p = readPeakToPeak();             // 약 50ms 걸린다
  env += (p2p - env) * SMOOTH;            // 부드럽게

  // 0점 다시 맞추기: 0점 근처나 아래의 소리(=조용함)만 써서 평균을 천천히 따라간다
  if (env < noiseFloor + 20) {
    float k = (env < noiseFloor - 20) ? 0.05 : 0.01;     // 0점이 너무 높으면 약 1초, 아니면 약 5초에 걸쳐 따라감
    quietAvg += (env - quietAvg) * k;
    float target = quietAvg * 1.25 + FLOOR_MARGIN;        // 조용할 때 평균보다 25% + 여유 위
    noiseFloor += (target - noiseFloor) * k;
  }
  float vol = toVolume(env);
  float volNow = toVolume(p2p);           // 순간 값 (아주 큰 소리 판단용)

  unsigned long now = millis();
  float dt = (now - lastMs) / 1000.0;
  lastMs = now;

  step(vol, volNow, dt);
  writeLight(level);

  // 시리얼 플로터용: 원래 폭, 소리 크기, 두 기준선, 밝기(0~100)
  Serial.print("p2p:");       Serial.print(p2p);
  Serial.print(" floor:");    Serial.print(noiseFloor, 0);
  Serial.print(" vol:");      Serial.print(vol, 1);
  Serial.print(" db:");       Serial.print(30 + vol * 0.6, 0);   // 웹사이트 '현재 데시벨'과 같은 눈금 (추정값)
  Serial.print(" talk:");     Serial.print(TALK_TH, 0);
  Serial.print(" conflict:"); Serial.print(CONFLICT_TH, 0);
  Serial.print(" light:");    Serial.print(level * 100, 0);
  Serial.print(" state:");    Serial.println((int)state);   // 0 침묵, 1 대화, 2 유지, 3 갈등
}
