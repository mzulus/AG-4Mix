#pragma once
#include <Arduino.h>

void dueEsp32LinkBegin();
void dueEsp32LinkUpdate();
// Odbior do kolejki podczas SD; bez wywolywania GUI i bez parsowania ramek.
void dueEsp32LinkCaptureRx();
bool dueEsp32LinkIsAlive();

// Krytyczne komendy TUNING z ACK/retry.
// Zwraca false tylko gdy inna krytyczna komenda juz czeka na potwierdzenie.
bool dueEsp32LinkSendCriticalTuneCommand(const char* payload, const char* ackTag);
void dueEsp32LinkSendMasterDb(float db);
void dueEsp32LinkSendMicGainDb(float db);
void dueEsp32LinkSendBluetoothDb(float db);
void dueEsp32LinkSendLineGain(float val);
void dueEsp32LinkSendLineFader(float val);
void dueEsp32LinkSendBluetoothFader(float val);
void dueEsp32LinkSendMicFader(float val);
void dueEsp32LinkSendAuxFader(float val);
void dueEsp32LinkSendGenerator440Db(float db);
void dueEsp32LinkSendMicSwitch(bool on);
void dueEsp32LinkSendBluetoothSwitch(bool on);
void dueEsp32LinkSendLineSwitch(bool on);
void dueEsp32LinkGetLineSource();
void dueEsp32LinkSendLineSource(bool digital);
void dueEsp32LinkSendAuxSwitch(bool on);
void dueEsp32LinkSendSumSwitch(bool on);
void dueEsp32LinkSendMicLimiter(bool on);
void dueEsp32LinkSendBluetoothLimiter(bool on);
void dueEsp32LinkSendLineLimiter(bool on);
void dueEsp32LinkSendSumLimiter(bool on);
void dueEsp32LinkSendMicDoubler(bool on);
void dueEsp32LinkSendAuxEq20PrePost(bool post);
void dueEsp32LinkSendSumEq20PrePost(bool post);
void dueEsp32LinkSendMicDoublerStrengthDb(float db);
void dueEsp32LinkSendSubBass(float freqHz, float db);

void dueEsp32LinkSendMicEq6BandDb(uint8_t band, float db);
void dueEsp32LinkSendBtEq5BandDb(uint8_t band, float db);
void dueEsp32LinkSendLineEq5BandDb(uint8_t band, float db);
void dueEsp32LinkSendBtPeq4Band(uint8_t band, float freqHz, float q, float db);
void dueEsp32LinkSendLinePeq4Band(uint8_t band, float freqHz, float q, float db);
void dueEsp32LinkSendEq20BandDb(char channel, uint8_t band, float db);

// Coalesced touch edits; direct Send functions supersede queued values.
void dueEsp32LinkQueueMicEq6BandDb(uint8_t band, float db);
void dueEsp32LinkQueueBtPeq4Band(uint8_t band, float freqHz, float q, float db);
void dueEsp32LinkQueueLinePeq4Band(uint8_t band, float freqHz, float q, float db);
void dueEsp32LinkQueueEq20BandDb(char channel, uint8_t band, float db);
void dueEsp32LinkFlushEqDrag();

void dueEsp32LinkGetBtLimiterScalars();
void dueEsp32LinkSetBtLimiterScalar(uint8_t id,float value);

void dueEsp32LinkResetBtLimiter();

void dueEsp32LinkGetBtLimiterCurve();
void dueEsp32LinkSetBtLimiterCurve(uint8_t id,float value);

void dueEsp32LinkGetBtLimiterMemories();
void dueEsp32LinkBtLimiterMemory(bool save,uint8_t slot);

void dueEsp32LinkGetLineLimiterScalars();
void dueEsp32LinkSetLineLimiterScalar(uint8_t id,float value);

void dueEsp32LinkResetLineLimiter();

void dueEsp32LinkGetLineLimiterCurve();
void dueEsp32LinkSetLineLimiterCurve(uint8_t id,float value);

void dueEsp32LinkGetLineLimiterMemories();
void dueEsp32LinkLineLimiterMemory(bool save,uint8_t slot);

void dueEsp32LinkGetMicLimiterScalars();
void dueEsp32LinkSetMicLimiterScalar(uint8_t id,float value);

void dueEsp32LinkResetMicLimiter();

void dueEsp32LinkGetMicLimiterCurve();
void dueEsp32LinkSetMicLimiterCurve(uint8_t id,float value);

void dueEsp32LinkGetMicLimiterMemories();
void dueEsp32LinkMicLimiterMemory(bool save,uint8_t slot);

void dueEsp32LinkGetSumLimiterScalars();
void dueEsp32LinkSetSumLimiterScalar(uint8_t id,float value);

void dueEsp32LinkResetSumLimiter();

void dueEsp32LinkGetSumLimiterCurve();
void dueEsp32LinkSetSumLimiterCurve(uint8_t id,float value);

void dueEsp32LinkGetSumLimiterMemories();
void dueEsp32LinkSumLimiterMemory(bool save,uint8_t slot);


void dueEsp32LinkGetSettingState();
void dueEsp32LinkSendMixerMicInside(bool inside);

void dueEsp32LinkSetGenerator(int id,int value);

void dueEsp32LinkGetSweep();
void dueEsp32LinkSetSweep(const unsigned long values[4]);

void dueEsp32LinkGetSine();
void dueEsp32LinkSetSine(const unsigned long v[4]);

