// ==========================================
// ESP32 WROOM → I2S MASTER → S3
// Audio 16-bit stereo @44.1 kHz
// Stały headroom -15 dBFS dla DSP
// ==========================================

#include <Arduino.h>
#include "trans_blue.h"
#include "trans_wroom_master.h"

static const size_t IN_BYTES  = 2048;
static const size_t SAMPLES   = IN_BYTES / 2;

static uint8_t  g_in[IN_BYTES];
static int16_t  g_out[SAMPLES];

// ===== STAŁE TŁUMIENIE -15 dB =====
// -15 dB → mnożnik ≈ 0.1778
// Q15 = 5825
static const int32_t INPUT_GAIN_Q15 = 5825;

void setup()
{
  Serial.begin(115200);
  delay(400);
  Serial.println("\n[WROOM] A2DP → I2S MASTER (-15 dB headroom)");

  if (!TransWroomMaster::init())
  {
    Serial.println("[ERR] I2S MASTER init failed!");
    while(1);
  }

  if (!TransBlue::begin("WROOM-MASTER"))
  {
    Serial.println("[ERR] BT init failed");
    while(1);
  }
}

// Jeden blok = 512 ramek stereo = 11,61 ms przy 44,1 kHz.
// Czytamy pelne bloki, zeby nie zmieniac dlugosci ramek I2S.
static uint8_t g_discard[256];
static bool g_was_playing = false;
static bool g_primed = false;
static size_t g_pending = 0;
static const size_t PREBUFFER_BYTES = IN_BYTES * 4;

void loop()
{
  const bool playing = TransBlue::is_connected() && TransBlue::is_playing();
  if (!playing) {
    // Usuwamy stary dzwiek po rozlaczeniu / zatrzymaniu.
    while (TransBlue::available_bytes() != 0)
      if (TransBlue::read(g_discard, sizeof(g_discard), 0) == 0) break;
    g_was_playing = false;
    g_primed = false;
    g_pending = 0;
    memset(g_out, 0, sizeof(g_out));
    TransWroomMaster::write(g_out, sizeof(g_out));
    return;
  }
  if (!g_was_playing) {
    g_was_playing = true;
    g_primed = false;
    g_pending = 0;
  }
  if (!g_primed && TransBlue::available_bytes() >= PREBUFFER_BYTES)
    g_primed = true;

  // Zapis stalej dlugosci zapewnia regularny takt I2S.
  memset(g_out, 0, sizeof(g_out));
  if (g_primed) {
    // StreamBuffer moze zwrocic mniej niz zadano: skladamy caly blok.
    const size_t need = IN_BYTES - g_pending;
    if (TransBlue::available_bytes() >= need) {
      const size_t got = TransBlue::read(g_in + g_pending, need, 0);
      g_pending += got;
    }
    if (g_pending == IN_BYTES) {
      for (size_t i = 0; i < SAMPLES; ++i) {
        const uint16_t u = (uint16_t)g_in[2*i] |
                           ((uint16_t)g_in[2*i+1] << 8);
        const int16_t sample = (int16_t)u;
        g_out[i] = (int16_t)(((int32_t)sample * INPUT_GAIN_Q15) / 32768);
      }
      g_pending = 0;
    } else {
      // Niedobor: wyciszamy ten blok, bez przesuwania kanalow stereo.
      // Zachowujemy czesciowe dane do nastepnego obiegu.
      g_primed = false;
      g_pending = 0;
    }
  }
  TransWroomMaster::write(g_out, sizeof(g_out));
}
