#pragma once
#include "types.h"
#include "stdclass.h"

namespace aica
{

extern RamRegion aica_ram;
u32 GetRTC_now();
template<typename T> T readRtcReg(u32 addr);
template<typename T> void writeRtcReg(u32 addr, T data);
template<typename T> T readAicaReg(u32 addr);
template<typename T> void writeAicaReg(u32 addr, T data);

void init();
void reset(bool hard);
void term();
void timeStep();
#if defined(FLYCAST_A35_AICA_PROBE) || defined(FLYCAST_A35_AICA_BATCHED)
enum class SyncPoint { RegisterRead, RegisterWrite, RamRead, RamWrite, Dma, Vblank, Lifecycle, Count };
void syncPoint(SyncPoint point);
void logSyncPoints();
#endif
#ifdef FLYCAST_A35_AICA_DEFERRED
bool deferWrite(u32 address, u32 value, u32 width, SyncPoint point);
#endif
void serialize(Serializer& ser);
void deserialize(Deserializer& deser);

void initRtc();
void resetRtc(bool hard);
void termRtc();

void setMidiReceiver(void (*handler)(u8 data));
void midiSend(u8 data);

void sbInit();
void sbReset(bool hard);
void sbTerm();

}
