#include <Arduino.h>
#include <ESP_I2S.h>
#include <U8g2lib.h>
#include <Wire.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/stream_buffer.h"
#include "usb/usb_host.h"

// Step 9: treat the audio area as one continuous stream. TOC entries are used
// only for seeking and for announcing track-number changes during playback.

static constexpr int I2S_SDIN_PIN = 4;
static constexpr int I2S_BCLK_PIN = 5;
static constexpr int I2S_LRCLK_PIN = 6;
static constexpr int I2S_MCLK_PIN = 7;
static constexpr int OLED_SDA_PIN = 8;
static constexpr int OLED_SCL_PIN = 9;
static constexpr int BUTTON_PREV_PIN = 10;
static constexpr int BUTTON_PLAY_PIN = 11;
static constexpr int BUTTON_NEXT_PIN = 12;
static constexpr int BUTTON_SEEK_BACK_PIN = 13;
static constexpr int BUTTON_STOP_PIN = 14;
static constexpr int BUTTON_SEEK_FWD_PIN = 15;
static constexpr size_t CDDA_SECTOR_BYTES = 2352;
// About 533 ms of protection against seek/retry delays caused by vibration.
static constexpr size_t AUDIO_PREBUFFER_SECTORS = 40;
static constexpr size_t AUDIO_BUFFER_SECTORS = 48;

static I2SClass i2s;
static U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(
    U8G2_R0, U8X8_PIN_NONE, OLED_SCL_PIN, OLED_SDA_PIN);
static StreamBufferHandle_t audioBuffer = nullptr;
static TaskHandle_t audioTaskHandle = nullptr;
static TaskHandle_t uiTaskHandle = nullptr;
static QueueHandle_t uiCommandQueue = nullptr;
static QueueHandle_t uiSnapshotQueue = nullptr;
static volatile uint32_t audioBytesWritten = 0;
static volatile uint32_t audioUnderrunChunks = 0;
static volatile bool playbackPaused = false;
static volatile bool playbackFinished = false;
static volatile bool readCdFinished = false;
static volatile bool playbackAbort = false;
static volatile bool userStopRequested = false;
static volatile bool readPausedWaiting = false;
static volatile bool pauseKeepAlive = false;
static volatile bool stoppedMediaPoll = false;

static usb_host_client_handle_t usbClient = nullptr;
static usb_device_handle_t usbDevice = nullptr;
static usb_transfer_t *botTransfer = nullptr;
static uint8_t mscInterface = 0xFF;
static uint8_t bulkInEndpoint = 0;
static uint8_t bulkOutEndpoint = 0;
static uint32_t botTag = 0;
static uint32_t scsiDataLength = 0;
static uint8_t lastSenseKey = 0;
static uint8_t lastSenseAsc = 0;
static uint8_t lastSenseAscq = 0;
static uint8_t unitAttentionRetries = 0;
static uint8_t readyPollCount = 0;
static uint8_t cswStallRetries = 0;
static bool scsiCommandScheduled = false;
static uint32_t scsiCommandDueAt = 0;
struct TocTrack {
  uint8_t number;
  int32_t startLba;
  bool isAudio;
};
static TocTrack tocTracks[99] = {};
static uint8_t tocTrackCount = 0;
static int32_t discLeadOutLba = 0;
static bool discLeadOutFound = false;
static uint8_t displayedTrackIndex = 0;
static volatile int8_t requestedTrackIndex = -1;
static volatile int32_t requestedPlaybackLba = -1;
static volatile int32_t playbackPlayedLba = 0;
static int32_t playbackStartLba = 0;
static volatile uint8_t playbackTrackIndex = 0;
static uint16_t tocTransferLength = 4;
static uint32_t playbackSectorTarget = 0;
static int32_t readCdLba = 0;
static uint32_t readCdSectorsCompleted = 0;
static uint32_t readCdShortSectors = 0;
static uint32_t readCdBytesReceived = 0;
static uint32_t readCdStartedAt = 0;
static uint32_t readCdHash = 2166136261UL;
static uint32_t concealedSectorCount = 0;
static uint8_t silenceSector[CDDA_SECTOR_BYTES] = {};

enum class RepeatMode : uint8_t { Off, All, One };
static volatile RepeatMode repeatMode = RepeatMode::Off;
static volatile bool shuffleEnabled = false;
static volatile int8_t autoStartTrackIndex = -1;
static uint8_t shuffleOrder[99] = {};
static uint8_t shuffleOrderCount = 0;
static uint8_t shuffleOrderPosition = 0;

enum class PlayerStatus : uint8_t {
  WaitingDrive,
  CheckingDisc,
  WaitingDisc,
  SpinningUp,
  ReadingToc,
  Buffering,
  Playing,
  Paused,
  Stopped,
  Error
};
static volatile PlayerStatus playerStatus = PlayerStatus::WaitingDrive;

// UI task -> USB/CD loop: commands only. The UI task never calls SCSI/BOT code.
enum class UiCommand : uint8_t {
  Prev, PlayPause, Next, SeekBack, Stop, SeekForward
};

struct UiSnapshot {
  PlayerStatus status;
  uint8_t trackNumber;
  uint8_t trackCount;
  uint16_t elapsedSeconds;
  uint8_t progressPercent;
  bool hasDisc;
};

static void publishUiSnapshot();

static void buildShuffleOrder(int firstTrackIndex = -1);

static void buildShuffleOrder(int firstTrackIndex) {
  shuffleOrderCount = 0;
  shuffleOrderPosition = 0;
  for (uint8_t i = 0; i < tocTrackCount; ++i) {
    if (tocTracks[i].isAudio) shuffleOrder[shuffleOrderCount++] = i;
  }
  for (int i = shuffleOrderCount - 1; i > 0; --i) {
    const int j = random(i + 1);
    const uint8_t tmp = shuffleOrder[i];
    shuffleOrder[i] = shuffleOrder[j];
    shuffleOrder[j] = tmp;
  }
  if (firstTrackIndex >= 0) {
    for (uint8_t i = 0; i < shuffleOrderCount; ++i) {
      if (shuffleOrder[i] == firstTrackIndex) {
        const uint8_t tmp = shuffleOrder[0];
        shuffleOrder[0] = shuffleOrder[i];
        shuffleOrder[i] = tmp;
        break;
      }
    }
  }
  Serial.print("Shuffle order:");
  for (uint8_t i = 0; i < shuffleOrderCount; ++i) {
    Serial.printf(" %u", tocTracks[shuffleOrder[i]].number);
  }
  Serial.println();
}

enum class BotPhase : uint8_t { Idle, Cbw, DataIn, Csw };
static BotPhase botPhase = BotPhase::Idle;

enum class ScsiCommand : uint8_t {
  Inquiry,
  TestUnitReady,
  RequestSense,
  ReadTocHeader,
  ReadToc,
  ReadCd
};
static ScsiCommand scsiCommand = ScsiCommand::Inquiry;
static ScsiCommand commandBeforeSense = ScsiCommand::TestUnitReady;
static ScsiCommand scheduledScsiCommand = ScsiCommand::TestUnitReady;

static void audioOutputTask(void *) {
  uint8_t chunk[1024];  // Divisible by one 4-byte stereo sample frame.
  const size_t prebufferBytes = AUDIO_PREBUFFER_SECTORS * CDDA_SECTOR_BYTES;

  while (true) {
    while (xStreamBufferBytesAvailable(audioBuffer) < prebufferBytes) {
      vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (playbackAbort) {
      xStreamBufferReset(audioBuffer);
      continue;
    }
    Serial.println("I2S playback started (44.1 kHz, 16-bit, stereo).");
    playbackFinished = false;
    playerStatus = playbackPaused ? PlayerStatus::Paused
                                  : PlayerStatus::Playing;
    displayedTrackIndex = 0;
    while (displayedTrackIndex + 1 < tocTrackCount &&
           playbackStartLba >= tocTracks[displayedTrackIndex + 1].startLba) {
      ++displayedTrackIndex;
    }
    if (tocTrackCount > 0) {
      Serial.printf("Track %u\n", tocTracks[0].number);
    }

    while (!playbackAbort && (uint64_t)audioBytesWritten <
           (uint64_t)playbackSectorTarget * CDDA_SECTOR_BYTES) {
      memset(chunk, 0, sizeof(chunk));
      if (playbackPaused) {
        playerStatus = PlayerStatus::Paused;
        i2s.write(chunk, sizeof(chunk));
        continue;
      }
      playerStatus = PlayerStatus::Playing;
      const uint64_t bytesRemaining =
          (uint64_t)playbackSectorTarget * CDDA_SECTOR_BYTES -
          audioBytesWritten;
      const size_t wanted = min((uint64_t)sizeof(chunk), bytesRemaining);
      const size_t received = xStreamBufferReceive(
          audioBuffer, chunk, wanted, pdMS_TO_TICKS(2));
      if (received < wanted) {
        // Keep BCLK/LRCLK/MCLK and DMA running. Missing samples become silence
        // instead of a stopped/underrunning I2S stream that sounds like noise.
        ++audioUnderrunChunks;
      }
      const size_t written = i2s.write(chunk, sizeof(chunk));
      audioBytesWritten += received;
      if (written != sizeof(chunk)) {
        Serial.printf("I2S short write: %u/%u bytes\n", (unsigned)written,
                      (unsigned)sizeof(chunk));
      }

      const int32_t playedLba =
          playbackStartLba + audioBytesWritten / CDDA_SECTOR_BYTES;
      playbackPlayedLba = playedLba;
      const bool reachedSingleTrackEnd =
          (shuffleEnabled || repeatMode == RepeatMode::One) &&
          (uint64_t)audioBytesWritten >=
              (uint64_t)playbackSectorTarget * CDDA_SECTOR_BYTES;
      while (!reachedSingleTrackEnd &&
             displayedTrackIndex + 1 < tocTrackCount &&
             playedLba >= tocTracks[displayedTrackIndex + 1].startLba) {
        ++displayedTrackIndex;
        Serial.printf("Track %u\n", tocTracks[displayedTrackIndex].number);
      }
    }
    if (playbackAbort) {
      memset(chunk, 0, sizeof(chunk));
      i2s.write(chunk, sizeof(chunk));
      if (!userStopRequested) playbackFinished = false;
      continue;
    }
    Serial.printf("I2S playback finished: %lu bytes written.\n",
                  (unsigned long)audioBytesWritten);
    Serial.printf("I2S underrun/silence chunks: %lu.\n",
                  (unsigned long)audioUnderrunChunks);
    playbackFinished = true;
    playerStatus = PlayerStatus::Stopped;
    stoppedMediaPoll = true;
    int8_t nextTrack = -1;
    if (!userStopRequested && tocTrackCount > 0) {
      if (repeatMode == RepeatMode::One) {
        nextTrack = playbackTrackIndex;
      } else if (shuffleEnabled) {
        if (shuffleOrderPosition + 1 < shuffleOrderCount) {
          nextTrack = shuffleOrder[++shuffleOrderPosition];
        } else if (repeatMode == RepeatMode::All) {
          buildShuffleOrder();
          if (shuffleOrderCount > 0) nextTrack = shuffleOrder[0];
        }
      } else if (repeatMode == RepeatMode::All) {
        nextTrack = 0;
      }
    }
    if (nextTrack >= 0) {
      autoStartTrackIndex = nextTrack;
      playerStatus = PlayerStatus::Buffering;
    } else if (tocTrackCount > 0) {
      displayedTrackIndex = 0;
      playbackStartLba = tocTracks[0].startLba;
      playbackPlayedLba = tocTracks[0].startLba;
      Serial.println("Playback stopped. Returned to Track 1.");
    }
    // Return to the prebuffer wait at the top of the loop. A button-triggered
    // seek can now fill the buffer and start playback again.
  }
}

static bool startI2sAudio() {
  audioBuffer = xStreamBufferCreate(
      AUDIO_BUFFER_SECTORS * CDDA_SECTOR_BYTES + 1, 1);
  if (audioBuffer == nullptr) {
    Serial.println("Could not allocate CD-DA audio ring buffer.");
    return false;
  }

  i2s.setPins(I2S_BCLK_PIN, I2S_LRCLK_PIN, I2S_SDIN_PIN, -1,
              I2S_MCLK_PIN);
  if (!i2s.begin(I2S_MODE_STD, 44100, I2S_DATA_BIT_WIDTH_16BIT,
                 I2S_SLOT_MODE_STEREO, I2S_STD_SLOT_BOTH)) {
    Serial.println("Could not initialize I2S output.");
    vStreamBufferDelete(audioBuffer);
    audioBuffer = nullptr;
    return false;
  }

  // Core 0: time-critical I2S output. Keep this above the UI task priority.
  if (xTaskCreatePinnedToCore(audioOutputTask, "cdda_i2s", 4096, nullptr, 3,
                              &audioTaskHandle, 0) != pdPASS) {
    Serial.println("Could not create I2S output task.");
    i2s.end();
    vStreamBufferDelete(audioBuffer);
    audioBuffer = nullptr;
    return false;
  }
  Serial.println("I2S ready: SDIN=4 BCLK=5 LRCLK=6 MCLK=7, full-scale output.");
  return true;
}

struct __attribute__((packed)) CommandBlockWrapper {
  uint32_t signature;
  uint32_t tag;
  uint32_t transferLength;
  uint8_t flags;
  uint8_t lun;
  uint8_t commandLength;
  uint8_t command[16];
};

struct __attribute__((packed)) CommandStatusWrapper {
  uint32_t signature;
  uint32_t tag;
  uint32_t residue;
  uint8_t status;
};

static_assert(sizeof(CommandBlockWrapper) == 31, "Invalid BOT CBW size");
static_assert(sizeof(CommandStatusWrapper) == 13, "Invalid BOT CSW size");

static void handleBotTransfer(usb_transfer_t *transfer);
static void startScsiCommand(ScsiCommand command);
static void scheduleScsiCommand(ScsiCommand command, uint32_t delayMs);
static bool submitBotTransfer(uint8_t endpoint, int bytes, BotPhase phase);
static const char *scsiCommandName(ScsiCommand command);

static void scheduleScsiCommand(ScsiCommand command, uint32_t delayMs) {
  scheduledScsiCommand = command;
  scsiCommandDueAt = millis() + delayMs;
  scsiCommandScheduled = true;
}

static bool submitBotTransfer(uint8_t endpoint, int bytes, BotPhase phase) {
  botTransfer->device_handle = usbDevice;
  botTransfer->bEndpointAddress = endpoint;
  botTransfer->num_bytes = bytes;
  botTransfer->callback = handleBotTransfer;
  botTransfer->context = nullptr;
  botPhase = phase;
  esp_err_t err = usb_host_transfer_submit(botTransfer);
  if (err != ESP_OK) {
    botPhase = BotPhase::Idle;
    Serial.printf("BOT transfer submit failed: %s\n", esp_err_to_name(err));
    return false;
  }
  return true;
}

static void printInquiryResponse(const uint8_t *data, size_t length) {
  if (length < 36) {
    Serial.printf("Short INQUIRY response: %u byte(s)\n", (unsigned)length);
    return;
  }

  char vendor[9] = {};
  char product[17] = {};
  char revision[5] = {};
  memcpy(vendor, data + 8, 8);
  memcpy(product, data + 16, 16);
  memcpy(revision, data + 32, 4);

  const uint8_t peripheralType = data[0] & 0x1F;
  Serial.println("SCSI INQUIRY response:");
  Serial.printf("  Peripheral type: 0x%02X%s\n", peripheralType,
                peripheralType == 0x05 ? " (CD/DVD device)" : "");
  Serial.printf("  Removable media: %s\n", (data[1] & 0x80) ? "yes" : "no");
  Serial.printf("  Vendor:   [%s]\n", vendor);
  Serial.printf("  Product:  [%s]\n", product);
  Serial.printf("  Revision: [%s]\n", revision);
}

static const char *senseDescription(uint8_t key, uint8_t asc, uint8_t ascq) {
  if (key == 0x02 && asc == 0x3A) return "No medium in drive";
  if (key == 0x02 && asc == 0x04 && ascq == 0x01) return "Becoming ready";
  if (key == 0x02 && asc == 0x04) return "Logical unit not ready";
  if (key == 0x06 && asc == 0x28) return "Medium may have changed";
  if (key == 0x06 && asc == 0x29) return "Device reset occurred";
  if (key == 0x05 && asc == 0x20) return "Unsupported command";
  return "See SCSI sense key / ASC / ASCQ";
}

static void enterNoDiscState() {
  stoppedMediaPoll = false;
  playbackAbort = true;
  userStopRequested = false;
  playbackPaused = false;
  pauseKeepAlive = false;
  readPausedWaiting = false;
  readCdFinished = false;
  playbackFinished = false;
  requestedTrackIndex = -1;
  requestedPlaybackLba = -1;
  tocTrackCount = 0;
  discLeadOutFound = false;
  shuffleOrderCount = 0;
  shuffleOrderPosition = 0;
  playerStatus = PlayerStatus::WaitingDisc;
  Serial.println("No disc. Waiting for media insertion...");
}

static void printRequestSenseResponse(const uint8_t *data, size_t length) {
  if (length < 14) {
    Serial.printf("Short REQUEST SENSE response: %u byte(s)\n",
                  (unsigned)length);
    return;
  }
  const uint8_t key = data[2] & 0x0F;
  const uint8_t asc = data[12];
  const uint8_t ascq = data[13];
  lastSenseKey = key;
  lastSenseAsc = asc;
  lastSenseAscq = ascq;
  Serial.println("SCSI REQUEST SENSE response:");
  Serial.printf("  Sense Key: 0x%02X\n", key);
  Serial.printf("  ASC/ASCQ:  0x%02X/0x%02X\n", asc, ascq);
  Serial.printf("  Meaning:   %s\n", senseDescription(key, asc, ascq));
}

static void printTocResponse(const uint8_t *data, size_t length) {
  if (length < 4) {
    Serial.printf("Short READ TOC response: %u byte(s)\n", (unsigned)length);
    return;
  }

  const size_t reportedLength = ((size_t)data[0] << 8) | data[1];
  const size_t totalLength = min(length, reportedLength + 2);
  tocTrackCount = 0;
  discLeadOutFound = false;
  Serial.println("CD Table of Contents:");
  Serial.printf("  First track: %u\n", data[2]);
  Serial.printf("  Last track:  %u\n", data[3]);

  for (size_t offset = 4; offset + 8 <= totalLength; offset += 8) {
    const uint8_t *entry = data + offset;
    const uint8_t control = entry[1] & 0x0F;
    const uint8_t track = entry[2];
    const uint8_t minute = entry[5];
    const uint8_t second = entry[6];
    const uint8_t frame = entry[7];
    const char *kind = (control & 0x04) ? "data" : "audio";
    const int32_t entryLba =
        ((int32_t)minute * 60 + second) * 75 + frame - 150;

    if (track == 0xAA) {
      discLeadOutLba = entryLba;
      discLeadOutFound = true;
      Serial.printf("  Lead-out: %02u:%02u:%02u\n", minute, second, frame);
    } else {
      Serial.printf("  Track %2u: %02u:%02u:%02u  %s\n", track, minute,
                    second, frame, kind);
      if (tocTrackCount < 99) {
        tocTracks[tocTrackCount].number = track;
        tocTracks[tocTrackCount].startLba = entryLba;
        tocTracks[tocTrackCount].isAudio = !(control & 0x04);
        ++tocTrackCount;
      }
    }
  }
}

static bool parseTocHeader(const uint8_t *data, size_t length) {
  if (length < 4 || data[3] < data[2]) {
    Serial.println("Invalid READ TOC header.");
    return false;
  }
  const uint16_t trackDescriptors = (uint16_t)data[3] - data[2] + 1;
  // Four header bytes, one descriptor per track, and one lead-out descriptor.
  tocTransferLength = 4 + (trackDescriptors + 1) * 8;
  Serial.printf("TOC header: tracks %u-%u, requesting %u bytes.\n", data[2],
                data[3], tocTransferLength);
  return true;
}

static void printCdAudioSector(const uint8_t *data, size_t length) {
  Serial.printf("CD-DA sector received: %u byte(s)\n", (unsigned)length);
  if (length < 2352) {
    Serial.println("RESULT: CD-DA sector was shorter than 2352 bytes.");
    return;
  }

  size_t nonZeroBytes = 0;
  uint32_t hash = 2166136261UL;
  for (size_t i = 0; i < 2352; ++i) {
    if (data[i] != 0) ++nonZeroBytes;
    hash = (hash ^ data[i]) * 16777619UL;
  }
  Serial.printf("  Non-zero bytes: %u / 2352\n", (unsigned)nonZeroBytes);
  Serial.printf("  FNV-1a checksum: %08lX\n", (unsigned long)hash);
  Serial.println("  First 8 stereo sample frames (signed 16-bit, little-endian):");
  for (size_t i = 0; i < 8; ++i) {
    const size_t p = i * 4;
    const int16_t left = (int16_t)(((uint16_t)data[p + 1] << 8) | data[p]);
    const int16_t right =
        (int16_t)(((uint16_t)data[p + 3] << 8) | data[p + 2]);
    Serial.printf("    %u: L=%6d R=%6d\n", (unsigned)i, left, right);
  }
  Serial.println("RESULT: One raw CD-DA audio sector reached ESP32 RAM.");
}

static void accountCdAudioSector(const uint8_t *data, size_t length) {
  readCdBytesReceived += length;
  if (length != 2352) ++readCdShortSectors;
  for (size_t i = 0; i < length; ++i) {
    readCdHash = (readCdHash ^ data[i]) * 16777619UL;
  }
}

static void queueCdAudioSector(uint8_t *data, size_t length) {
  if (audioBuffer == nullptr || length != CDDA_SECTOR_BYTES) return;

  // MMC READ CD returns each CD-DA sample least-significant byte first:
  // left low, left high, right low, right high. That already matches ESP32's
  // little-endian 16-bit I2S buffer layout, so no byte swapping is needed.

  const size_t queued = xStreamBufferSend(
      audioBuffer, data, length, pdMS_TO_TICKS(100));
  if (queued != length) {
    Serial.printf("Audio buffer overflow: queued %u/%u bytes\n",
                  (unsigned)queued, (unsigned)length);
  }
}

static void concealFailedReadCdSector() {
  ++concealedSectorCount;
  Serial.printf("READ CD LBA %ld failed; inserting silence "
                "(concealed sectors: %lu).\n",
                (long)readCdLba, (unsigned long)concealedSectorCount);
  accountCdAudioSector(silenceSector, sizeof(silenceSector));
  queueCdAudioSector(silenceSector, sizeof(silenceSector));
  ++readCdSectorsCompleted;

  if (readCdSectorsCompleted >= playbackSectorTarget) {
    readCdFinished = true;
    printReadCdBenchmark();
    return;
  }

  ++readCdLba;
  if (playbackPaused) {
    readPausedWaiting = true;
    pauseKeepAlive = true;
    scheduleScsiCommand(ScsiCommand::ReadCd, 500);
  } else {
    startScsiCommand(ScsiCommand::ReadCd);
  }
}

static void printReadCdBenchmark() {
  uint32_t elapsedMs = millis() - readCdStartedAt;
  if (elapsedMs == 0) elapsedMs = 1;
  const uint32_t bytesPerSecond =
      ((uint64_t)readCdBytesReceived * 1000) / elapsedMs;
  const uint32_t sectorsPerSecondX100 =
      ((uint64_t)readCdSectorsCompleted * 100000) / elapsedMs;

  Serial.println("CD-DA continuous read benchmark:");
  Serial.printf("  Sectors:       %lu / %lu\n",
                (unsigned long)readCdSectorsCompleted,
                (unsigned long)playbackSectorTarget);
  Serial.printf("  Bytes:         %lu\n", (unsigned long)readCdBytesReceived);
  Serial.printf("  Elapsed:       %lu ms\n", (unsigned long)elapsedMs);
  Serial.printf("  Throughput:    %lu bytes/s\n", (unsigned long)bytesPerSecond);
  Serial.printf("  Sector rate:   %lu.%02lu sectors/s\n",
                (unsigned long)(sectorsPerSecondX100 / 100),
                (unsigned long)(sectorsPerSecondX100 % 100));
  Serial.printf("  Short sectors: %lu\n",
                (unsigned long)readCdShortSectors);
  Serial.printf("  Concealed:     %lu sector(s)\n",
                (unsigned long)concealedSectorCount);
  Serial.printf("  Stream hash:   %08lX\n", (unsigned long)readCdHash);
  Serial.printf("RESULT: Continuous read is %s for real-time CD audio.\n",
                bytesPerSecond >= 176400 && readCdShortSectors == 0
                    ? "fast enough"
                    : "NOT fast enough");
}

static const char *scsiCommandName(ScsiCommand command) {
  switch (command) {
    case ScsiCommand::Inquiry: return "INQUIRY";
    case ScsiCommand::TestUnitReady: return "TEST UNIT READY";
    case ScsiCommand::RequestSense: return "REQUEST SENSE";
    case ScsiCommand::ReadTocHeader: return "READ TOC header";
    case ScsiCommand::ReadToc: return "READ TOC/PMA/ATIP";
    case ScsiCommand::ReadCd: return "READ CD";
  }
  return "unknown";
}

static void handleBotTransfer(usb_transfer_t *transfer) {
  if (transfer->status != USB_TRANSFER_STATUS_COMPLETED) {
    if (transfer->status == USB_TRANSFER_STATUS_STALL &&
        botPhase == BotPhase::Csw && cswStallRetries < 1) {
      ++cswStallRetries;
      Serial.println("CSW Bulk IN stalled; clearing endpoint halt and retrying...");
      esp_err_t clearErr =
          usb_host_endpoint_clear(usbDevice, bulkInEndpoint);
      if (clearErr == ESP_OK) {
        memset(transfer->data_buffer, 0, 64);
        submitBotTransfer(bulkInEndpoint, 64, BotPhase::Csw);
        return;
      }
      Serial.printf("Could not clear Bulk IN halt: %s\n",
                    esp_err_to_name(clearErr));
    }
    Serial.printf("BOT phase %u failed, USB status %u\n", (unsigned)botPhase,
                  (unsigned)transfer->status);
    botPhase = BotPhase::Idle;
    return;
  }

  if (botPhase == BotPhase::Cbw) {
    memset(transfer->data_buffer, 0, 64);
    // Bulk IN requests must be a multiple of the endpoint's 64-byte MPS.
    // Commands without a data phase proceed directly to their CSW.
    const int receiveBytes = (scsiDataLength + 63) & ~63;
    submitBotTransfer(bulkInEndpoint, receiveBytes == 0 ? 64 : receiveBytes,
                      scsiDataLength == 0 ? BotPhase::Csw : BotPhase::DataIn);
  } else if (botPhase == BotPhase::DataIn) {
    // On a failed data-in command, some BOT devices return the 13-byte CSW
    // immediately on the Bulk IN endpoint instead of a data payload. Consume
    // that CSW here; otherwise a second IN request would stall the endpoint.
    if (transfer->actual_num_bytes == (int)sizeof(CommandStatusWrapper)) {
      CommandStatusWrapper earlyCsw = {};
      memcpy(&earlyCsw, transfer->data_buffer, sizeof(earlyCsw));
      if (earlyCsw.signature == 0x53425355) {
        botPhase = BotPhase::Csw;
        handleBotTransfer(transfer);
        return;
      }
    }

    if (scsiCommand == ScsiCommand::Inquiry) {
      printInquiryResponse(transfer->data_buffer, transfer->actual_num_bytes);
    } else if (scsiCommand == ScsiCommand::RequestSense) {
      printRequestSenseResponse(transfer->data_buffer,
                                transfer->actual_num_bytes);
    } else if (scsiCommand == ScsiCommand::ReadTocHeader) {
      parseTocHeader(transfer->data_buffer, transfer->actual_num_bytes);
    } else if (scsiCommand == ScsiCommand::ReadToc) {
      printTocResponse(transfer->data_buffer, transfer->actual_num_bytes);
    } else if (scsiCommand == ScsiCommand::ReadCd) {
      if (!pauseKeepAlive) {
        accountCdAudioSector(transfer->data_buffer,
                             transfer->actual_num_bytes);
        queueCdAudioSector(transfer->data_buffer,
                           transfer->actual_num_bytes);
      }
    }
    memset(transfer->data_buffer, 0, 64);
    submitBotTransfer(bulkInEndpoint, 64, BotPhase::Csw);
  } else if (botPhase == BotPhase::Csw) {
    if (transfer->actual_num_bytes < (int)sizeof(CommandStatusWrapper)) {
      Serial.printf("Short BOT status response: %d byte(s)\n",
                    transfer->actual_num_bytes);
      botPhase = BotPhase::Idle;
      return;
    }

    CommandStatusWrapper csw = {};
    memcpy(&csw, transfer->data_buffer, sizeof(csw));
    if (csw.signature != 0x53425355 || csw.tag != botTag) {
      Serial.printf("Invalid BOT status: signature %08lX, tag %lu\n",
                    (unsigned long)csw.signature, (unsigned long)csw.tag);
      botPhase = BotPhase::Idle;
    } else {
      if (scsiCommand != ScsiCommand::ReadCd || csw.status != 0 ||
          readCdSectorsCompleted == 0 ||
          readCdSectorsCompleted + 1 == playbackSectorTarget) {
        Serial.printf("SCSI %s %s (status %u, residue %lu)\n",
                      scsiCommandName(scsiCommand),
                      csw.status == 0 ? "completed" : "failed", csw.status,
                      (unsigned long)csw.residue);
      }

      const ScsiCommand completedCommand = scsiCommand;
      const bool commandPassed = csw.status == 0;
      botPhase = BotPhase::Idle;
      if (completedCommand == ScsiCommand::Inquiry && commandPassed) {
        startScsiCommand(ScsiCommand::TestUnitReady);
      } else if (completedCommand == ScsiCommand::TestUnitReady) {
        if (commandPassed) {
          if (stoppedMediaPoll) {
            scheduleScsiCommand(ScsiCommand::TestUnitReady, 1000);
            return;
          }
          Serial.println("RESULT: Disc is present and the drive is ready.");
          playerStatus = PlayerStatus::ReadingToc;
          unitAttentionRetries = 0;
          readyPollCount = 0;
          startScsiCommand(ScsiCommand::ReadTocHeader);
        } else {
          commandBeforeSense = ScsiCommand::TestUnitReady;
          startScsiCommand(ScsiCommand::RequestSense);
        }
      } else if (completedCommand == ScsiCommand::ReadTocHeader) {
        if (commandPassed && tocTransferLength > 4) {
          startScsiCommand(ScsiCommand::ReadToc);
        } else if (!commandPassed) {
          commandBeforeSense = ScsiCommand::ReadTocHeader;
          startScsiCommand(ScsiCommand::RequestSense);
        }
      } else if (completedCommand == ScsiCommand::ReadToc) {
        if (!commandPassed) {
          commandBeforeSense = ScsiCommand::ReadToc;
          startScsiCommand(ScsiCommand::RequestSense);
        } else if (tocTrackCount > 0 && tocTracks[0].isAudio &&
                   discLeadOutFound &&
                   discLeadOutLba > tocTracks[0].startLba) {
          uint8_t initialTrackIndex = 0;
          if (shuffleEnabled) {
            buildShuffleOrder();
            if (shuffleOrderCount > 0) initialTrackIndex = shuffleOrder[0];
          }
          const int32_t initialEndLba =
              (shuffleEnabled || repeatMode == RepeatMode::One) &&
                      initialTrackIndex + 1 < tocTrackCount
                  ? tocTracks[initialTrackIndex + 1].startLba
                  : discLeadOutLba;
          playbackSectorTarget =
              initialEndLba - tocTracks[initialTrackIndex].startLba;
          Serial.printf("Continuous disc playback: LBA %ld to %ld "
                        "(%lu sectors, %lu seconds).\n",
                        (long)tocTracks[initialTrackIndex].startLba,
                        (long)initialEndLba,
                        (unsigned long)playbackSectorTarget,
                        (unsigned long)(playbackSectorTarget / 75));
          readCdLba = tocTracks[initialTrackIndex].startLba;
          playbackTrackIndex = initialTrackIndex;
          playbackStartLba = readCdLba;
          playbackPlayedLba = readCdLba;
          readCdSectorsCompleted = 0;
          readCdShortSectors = 0;
          readCdBytesReceived = 0;
          readCdHash = 2166136261UL;
          concealedSectorCount = 0;
          readCdStartedAt = millis();
          audioBytesWritten = 0;
          audioUnderrunChunks = 0;
          playbackFinished = false;
          readCdFinished = false;
          playbackAbort = false;
          userStopRequested = false;
          playerStatus = PlayerStatus::Buffering;
          if (audioBuffer != nullptr) {
            xStreamBufferReset(audioBuffer);
          }
          startScsiCommand(ScsiCommand::ReadCd);
        } else {
          Serial.println("RESULT: Disc does not start with an audio track.");
          playerStatus = PlayerStatus::Error;
        }
      } else if (completedCommand == ScsiCommand::ReadCd) {
        if (userStopRequested) {
          readCdFinished = true;
        } else if (!commandPassed) {
          commandBeforeSense = ScsiCommand::ReadCd;
          startScsiCommand(ScsiCommand::RequestSense);
        } else if (pauseKeepAlive) {
          if (playbackPaused) {
            scheduleScsiCommand(ScsiCommand::ReadCd, 500);
          } else {
            pauseKeepAlive = false;
            readPausedWaiting = false;
            startScsiCommand(ScsiCommand::ReadCd);
          }
        } else {
          ++readCdSectorsCompleted;
          if (requestedTrackIndex >= 0 &&
              requestedTrackIndex < tocTrackCount) {
            const uint8_t target = requestedTrackIndex;
            const int32_t targetLba = requestedPlaybackLba >= 0
                                          ? requestedPlaybackLba
                                          : tocTracks[target].startLba;
            requestedTrackIndex = -1;
            requestedPlaybackLba = -1;
            readCdLba = targetLba;
            playbackTrackIndex = target;
            playbackStartLba = readCdLba;
            playbackPlayedLba = readCdLba;
            const int32_t targetEndLba =
                (shuffleEnabled || repeatMode == RepeatMode::One) &&
                        target + 1 < tocTrackCount
                    ? tocTracks[target + 1].startLba
                    : discLeadOutLba;
            playbackSectorTarget = targetEndLba - readCdLba;
            readCdSectorsCompleted = 0;
            audioBytesWritten = 0;
            displayedTrackIndex = target;
            if (audioBuffer != nullptr) xStreamBufferReset(audioBuffer);
            Serial.printf("Seeking to Track %u (LBA %ld).\n",
                          tocTracks[target].number, (long)readCdLba);
            startScsiCommand(ScsiCommand::ReadCd);
          } else if (playbackPaused &&
                     readCdSectorsCompleted < playbackSectorTarget) {
            readPausedWaiting = true;
            // The completed LBA is already in the audio buffer. Keep the
            // drive spinning by repeatedly reading (and discarding) the next
            // LBA while paused.
            ++readCdLba;
            pauseKeepAlive = true;
            scheduleScsiCommand(ScsiCommand::ReadCd, 500);
          } else if (readCdSectorsCompleted < playbackSectorTarget) {
            ++readCdLba;
            if ((readCdSectorsCompleted % 750) == 0) {
              Serial.printf("  Played about %lu/%lu seconds...\n",
                            (unsigned long)(readCdSectorsCompleted / 75),
                            (unsigned long)(playbackSectorTarget / 75));
            }
            startScsiCommand(ScsiCommand::ReadCd);
          } else {
            readCdFinished = true;
            printReadCdBenchmark();
          }
        }
      } else if (completedCommand == ScsiCommand::RequestSense &&
                 commandPassed && lastSenseKey == 0x02 &&
                 lastSenseAsc == 0x3A) {
        enterNoDiscState();
        scheduleScsiCommand(ScsiCommand::TestUnitReady, 1000);
      } else if (completedCommand == ScsiCommand::RequestSense &&
                 commandPassed &&
                 commandBeforeSense == ScsiCommand::ReadCd &&
                 (lastSenseKey == 0x01 || lastSenseKey == 0x03 ||
                  lastSenseKey == 0x04 || lastSenseKey == 0x0B)) {
        Serial.printf("READ CD sense %02X/%02X/%02X at LBA %ld.\n",
                      lastSenseKey, lastSenseAsc, lastSenseAscq,
                      (long)readCdLba);
        concealFailedReadCdSector();
      } else if (completedCommand == ScsiCommand::RequestSense &&
                 commandPassed && lastSenseKey == 0x06 &&
                 unitAttentionRetries < 3) {
        // UNIT ATTENTION (for example 06/28/00 after media insertion) is
        // cleared by REQUEST SENSE. Retry the command that encountered it.
        ++unitAttentionRetries;
        Serial.printf("Unit attention cleared; scheduling %s retry (%u/3)...\n",
                      scsiCommandName(commandBeforeSense),
                      unitAttentionRetries);
        scheduleScsiCommand(commandBeforeSense, 250);
      } else if (completedCommand == ScsiCommand::RequestSense &&
                 commandPassed && lastSenseKey == 0x02 &&
                 lastSenseAsc == 0x04 && readyPollCount < 30) {
        // The drive is spinning up or identifying the newly inserted disc.
        // Poll without blocking USB event handling (up to about 30 seconds).
        ++readyPollCount;
        playerStatus = PlayerStatus::SpinningUp;
        Serial.printf("Drive is becoming ready; retrying in 1 second (%u/30)...\n",
                      readyPollCount);
        scheduleScsiCommand(ScsiCommand::TestUnitReady, 1000);
      }
    }
  }
}

static void startScsiCommand(ScsiCommand command) {
  CommandBlockWrapper cbw = {};
  cbw.signature = 0x43425355;
  cbw.tag = ++botTag;
  cswStallRetries = 0;
  scsiCommand = command;

  if (command == ScsiCommand::Inquiry) {
    cbw.commandLength = 6;
    scsiDataLength = 36;
    cbw.transferLength = scsiDataLength;
    cbw.flags = 0x80;
    cbw.command[0] = 0x12;
    cbw.command[4] = scsiDataLength;
  } else if (command == ScsiCommand::TestUnitReady) {
    cbw.commandLength = 6;
    scsiDataLength = 0;
    cbw.command[0] = 0x00;
  } else if (command == ScsiCommand::RequestSense) {
    cbw.commandLength = 6;
    scsiDataLength = 18;
    lastSenseKey = 0;
    lastSenseAsc = 0;
    lastSenseAscq = 0;
    cbw.transferLength = scsiDataLength;
    cbw.flags = 0x80;
    cbw.command[0] = 0x03;
    cbw.command[4] = scsiDataLength;
  } else if (command == ScsiCommand::ReadTocHeader ||
             command == ScsiCommand::ReadToc) {
    cbw.commandLength = 10;
    scsiDataLength = command == ScsiCommand::ReadTocHeader
                         ? 4
                         : tocTransferLength;
    cbw.transferLength = scsiDataLength;
    cbw.flags = 0x80;
    cbw.command[0] = 0x43;  // READ TOC/PMA/ATIP
    cbw.command[1] = 0x02;  // MSF addresses
    cbw.command[7] = scsiDataLength >> 8;
    cbw.command[8] = scsiDataLength & 0xFF;
  } else {
    cbw.commandLength = 12;
    scsiDataLength = 2352;
    cbw.transferLength = scsiDataLength;
    cbw.flags = 0x80;
    cbw.command[0] = 0xBE;  // READ CD
    cbw.command[1] = 0x04;  // Expected sector type: CD-DA
    cbw.command[2] = (uint32_t)readCdLba >> 24;
    cbw.command[3] = (uint32_t)readCdLba >> 16;
    cbw.command[4] = (uint32_t)readCdLba >> 8;
    cbw.command[5] = (uint32_t)readCdLba;
    cbw.command[8] = 1;     // Transfer one sector
    cbw.command[9] = 0x10;  // Return user data (2352-byte CD-DA payload)
  }
  memcpy(botTransfer->data_buffer, &cbw, sizeof(cbw));

  if (command != ScsiCommand::ReadCd || readCdSectorsCompleted == 0) {
    Serial.printf("Sending SCSI %s...\n", scsiCommandName(command));
  }
  submitBotTransfer(bulkOutEndpoint, sizeof(cbw), BotPhase::Cbw);
}

static void startScsiSequence() {
  esp_err_t err = usb_host_interface_claim(usbClient, usbDevice, mscInterface, 0);
  if (err != ESP_OK) {
    Serial.printf("Could not claim Mass Storage interface: %s\n",
                  esp_err_to_name(err));
    return;
  }

  err = usb_host_transfer_alloc(4096, 0, &botTransfer);
  if (err != ESP_OK) {
    Serial.printf("Could not allocate BOT transfer: %s\n", esp_err_to_name(err));
    usb_host_interface_release(usbClient, usbDevice, mscInterface);
    mscInterface = 0xFF;
    return;
  }
  startScsiCommand(ScsiCommand::Inquiry);
}

static const char *usbClassName(uint8_t classCode) {
  switch (classCode) {
    case 0x00: return "defined per interface";
    case 0x01: return "Audio";
    case 0x03: return "HID";
    case 0x08: return "Mass Storage";
    case 0x09: return "Hub";
    case 0x0A: return "CDC Data";
    case 0xEF: return "Miscellaneous";
    case 0xFF: return "Vendor specific";
    default:   return "unknown";
  }
}

static void printConfiguration(const usb_config_desc_t *config) {
  const uint8_t *p = config->val;
  const uint8_t *end = p + config->wTotalLength;
  bool massStorageFound = false;
  bool parsingMassStorage = false;

  Serial.printf("Configuration: %u interface(s), %u mA max\n",
                config->bNumInterfaces, config->bMaxPower * 2);

  while (p + 2 <= end) {
    const uint8_t length = p[0];
    const uint8_t type = p[1];
    if (length < 2 || p + length > end) {
      Serial.println("Malformed USB descriptor");
      break;
    }

    if (type == USB_B_DESCRIPTOR_TYPE_INTERFACE &&
        length >= sizeof(usb_intf_desc_t)) {
      const usb_intf_desc_t *intf =
          reinterpret_cast<const usb_intf_desc_t *>(p);
      Serial.printf("  Interface %u alt %u: class 0x%02X (%s), "
                    "subclass 0x%02X, protocol 0x%02X, endpoints %u\n",
                    intf->bInterfaceNumber, intf->bAlternateSetting,
                    intf->bInterfaceClass, usbClassName(intf->bInterfaceClass),
                    intf->bInterfaceSubClass, intf->bInterfaceProtocol,
                    intf->bNumEndpoints);
      massStorageFound |= (intf->bInterfaceClass == 0x08);
      parsingMassStorage = intf->bInterfaceClass == 0x08 &&
                           intf->bInterfaceProtocol == 0x50;
      if (parsingMassStorage && mscInterface == 0xFF) {
        mscInterface = intf->bInterfaceNumber;
      }
    } else if (type == USB_B_DESCRIPTOR_TYPE_ENDPOINT &&
               length >= sizeof(usb_ep_desc_t)) {
      const usb_ep_desc_t *ep = reinterpret_cast<const usb_ep_desc_t *>(p);
      Serial.printf("    Endpoint 0x%02X: attributes 0x%02X, max packet %u\n",
                    ep->bEndpointAddress, ep->bmAttributes, ep->wMaxPacketSize);
      if (parsingMassStorage &&
          (ep->bmAttributes & USB_BM_ATTRIBUTES_XFERTYPE_MASK) ==
              USB_BM_ATTRIBUTES_XFER_BULK) {
        if (ep->bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK) {
          bulkInEndpoint = ep->bEndpointAddress;
        } else {
          bulkOutEndpoint = ep->bEndpointAddress;
        }
      }
    }
    p += length;
  }

  if (massStorageFound) {
    Serial.println("RESULT: USB Mass Storage interface found (promising).");
    if (mscInterface != 0xFF && bulkInEndpoint != 0 && bulkOutEndpoint != 0) {
      startScsiSequence();
    } else {
      Serial.println("BOT endpoints were not found; INQUIRY not sent.");
    }
  } else {
    Serial.println("RESULT: device found, but no Mass Storage interface.");
  }
}

static void handleClientEvent(const usb_host_client_event_msg_t *event, void *) {
  if (event->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
    if (usbDevice != nullptr) {
      Serial.println("Another USB device was found; only one is handled for now.");
      return;
    }

    Serial.printf("\nUSB device connected at address %u\n", event->new_dev.address);
    playerStatus = PlayerStatus::CheckingDisc;
    esp_err_t err = usb_host_device_open(usbClient, event->new_dev.address,
                                         &usbDevice);
    if (err != ESP_OK) {
      Serial.printf("usb_host_device_open failed: %s\n", esp_err_to_name(err));
      return;
    }

    const usb_device_desc_t *deviceDesc = nullptr;
    err = usb_host_get_device_descriptor(usbDevice, &deviceDesc);
    if (err == ESP_OK) {
      Serial.printf("VID:PID = %04X:%04X\n", deviceDesc->idVendor,
                    deviceDesc->idProduct);
      Serial.printf("USB %x.%02x, device class 0x%02X (%s), EP0 packet %u\n",
                    deviceDesc->bcdUSB >> 8, deviceDesc->bcdUSB & 0xFF,
                    deviceDesc->bDeviceClass,
                    usbClassName(deviceDesc->bDeviceClass),
                    deviceDesc->bMaxPacketSize0);
    } else {
      Serial.printf("Could not read device descriptor: %s\n",
                    esp_err_to_name(err));
    }

    const usb_config_desc_t *configDesc = nullptr;
    err = usb_host_get_active_config_descriptor(usbDevice, &configDesc);
    if (err == ESP_OK) {
      printConfiguration(configDesc);
    } else {
      Serial.printf("Could not read configuration descriptor: %s\n",
                    esp_err_to_name(err));
    }
  } else if (event->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
    if (event->dev_gone.dev_hdl == usbDevice) {
      Serial.println("\nUSB device disconnected.");
                                          playbackAbort = true;
      playbackPaused = false;
      pauseKeepAlive = false;
      tocTrackCount = 0;
      shuffleOrderCount = 0;
      shuffleOrderPosition = 0;
      playerStatus = PlayerStatus::WaitingDrive;
      botPhase = BotPhase::Idle;
      if (botTransfer != nullptr) {
        usb_host_transfer_free(botTransfer);
        botTransfer = nullptr;
      }
      if (mscInterface != 0xFF) {
        usb_host_interface_release(usbClient, usbDevice, mscInterface);
      }
      esp_err_t err = usb_host_device_close(usbClient, usbDevice);
      if (err != ESP_OK) {
        Serial.printf("usb_host_device_close failed: %s\n",
                      esp_err_to_name(err));
      }
      usbDevice = nullptr;
      scsiCommandScheduled = false;
      mscInterface = 0xFF;
      bulkInEndpoint = 0;
      bulkOutEndpoint = 0;
    }
  }
}

struct UiButton {
  uint8_t pin;
  bool raw;
  bool stable;
  uint32_t changedAt;
  uint32_t pressedAt;
  uint32_t repeatedAt;
  bool pressEvent;
  bool releaseEvent;
  bool repeatEvent;
  bool longUsed;
};

static void updateButton(UiButton &button);
static UiButton uiButtons[] = {
    {BUTTON_PREV_PIN, true, true, 0, 0, 0, false, false, false, false},
    {BUTTON_PLAY_PIN, true, true, 0, 0, 0, false, false, false, false},
    {BUTTON_NEXT_PIN, true, true, 0, 0, 0, false, false, false, false},
    {BUTTON_SEEK_BACK_PIN, true, true, 0, 0, 0, false, false, false, false},
    {BUTTON_STOP_PIN, true, true, 0, 0, 0, false, false, false, false},
    {BUTTON_SEEK_FWD_PIN, true, true, 0, 0, 0, false, false, false, false},
};

static void updateButton(UiButton &button) {
  button.pressEvent = false;
  button.releaseEvent = false;
  button.repeatEvent = false;
  const bool raw = digitalRead(button.pin);
  const uint32_t now = millis();
  if (raw != button.raw) {
    button.raw = raw;
    button.changedAt = now;
  }
  if (raw != button.stable && now - button.changedAt >= 30) {
    button.stable = raw;
    if (!raw) {
      button.pressEvent = true;
      button.pressedAt = now;
      button.repeatedAt = now;
      button.longUsed = false;
    } else {
      button.releaseEvent = true;
    }
  }
  if (!button.stable && now - button.pressedAt >= 600 &&
      now - button.repeatedAt >= 250) {
    button.repeatedAt = now;
    button.repeatEvent = true;
    button.longUsed = true;
  }
}

static void requestTrack(uint8_t index) {
  if (index >= tocTrackCount || !tocTracks[index].isAudio) return;
  if (shuffleEnabled) {
    if (shuffleOrderCount == 0) buildShuffleOrder(index);
    for (uint8_t i = 0; i < shuffleOrderCount; ++i) {
      if (shuffleOrder[i] == index) {
        shuffleOrderPosition = i;
        break;
      }
    }
  }

  if ((playbackFinished || readCdFinished) && botPhase == BotPhase::Idle &&
      discLeadOutLba > tocTracks[index].startLba) {
    stoppedMediaPoll = false;
    scsiCommandScheduled = false;
    readCdLba = tocTracks[index].startLba;
    playbackStartLba = readCdLba;
    playbackTrackIndex = index;
    playbackPlayedLba = readCdLba;
    const int32_t endLba =
        (shuffleEnabled || repeatMode == RepeatMode::One) &&
                index + 1 < tocTrackCount
            ? tocTracks[index + 1].startLba
            : discLeadOutLba;
    playbackSectorTarget = endLba - readCdLba;
    readCdSectorsCompleted = 0;
    readCdShortSectors = 0;
    readCdBytesReceived = 0;
    readCdHash = 2166136261UL;
    concealedSectorCount = 0;
    readCdStartedAt = millis();
    audioBytesWritten = 0;
    audioUnderrunChunks = 0;
    playbackPaused = false;
    playbackAbort = false;
    userStopRequested = false;
    playbackFinished = false;
    readCdFinished = false;
    displayedTrackIndex = index;
    if (audioBuffer != nullptr) xStreamBufferReset(audioBuffer);
    Serial.printf("Restarting from Track %u (LBA %ld).\n",
                  tocTracks[index].number, (long)readCdLba);
    startScsiCommand(ScsiCommand::ReadCd);
    return;
  }

  requestedTrackIndex = index;
  requestedPlaybackLba = tocTracks[index].startLba;
  if (readPausedWaiting && botPhase == BotPhase::Idle) {
    readPausedWaiting = false;
    pauseKeepAlive = false;
    scsiCommandScheduled = false;
    startScsiCommand(ScsiCommand::ReadCd);
  }
}

static uint8_t trackIndexForLba(int32_t lba) {
  uint8_t index = 0;
  while (index + 1 < tocTrackCount &&
         lba >= tocTracks[index + 1].startLba) {
    ++index;
  }
  return index;
}

static void applyPlayModeWithoutSeeking() {
  if (tocTrackCount == 0 || playbackFinished || playbackAbort ||
      !discLeadOutFound) {
    return;
  }
  const uint8_t current = trackIndexForLba(playbackPlayedLba);
  playbackTrackIndex = current;
  const bool stopAtTrackEnd =
      shuffleEnabled || repeatMode == RepeatMode::One;
  const int32_t desiredEndLba =
      stopAtTrackEnd && current + 1 < tocTrackCount
          ? tocTracks[current + 1].startLba
          : discLeadOutLba;
  playbackSectorTarget = desiredEndLba - playbackStartLba;

  // If a previous single-track mode already stopped the reader while its
  // buffered audio is still draining, extending the boundary can resume from
  // the following sector without resetting audible position or the buffer.
  if (!stopAtTrackEnd && readCdFinished && botPhase == BotPhase::Idle &&
      readCdLba + 1 < desiredEndLba) {
    readCdFinished = false;
    ++readCdLba;
    startScsiCommand(ScsiCommand::ReadCd);
  }
}

static void stopPlayback() {
  if (tocTrackCount == 0) return;
  userStopRequested = true;
  playbackAbort = true;
  playbackPaused = false;
  pauseKeepAlive = false;
  readPausedWaiting = false;
  scsiCommandScheduled = false;
  readCdFinished = true;
  playbackFinished = true;
  autoStartTrackIndex = -1;
  displayedTrackIndex = 0;
  playbackStartLba = tocTracks[0].startLba;
  playbackPlayedLba = tocTracks[0].startLba;
  playerStatus = PlayerStatus::Stopped;
  stoppedMediaPoll = true;
  Serial.println("STOP: returned to Track 1.");
}

static void requestRelativeSeek(int32_t sectors) {
  if (tocTrackCount == 0 || !discLeadOutFound) return;
  const int32_t firstLba = tocTracks[0].startLba;
  const int32_t target = constrain((int32_t)playbackPlayedLba + sectors,
                                   firstLba, discLeadOutLba - 1);
  const uint8_t trackIndex = trackIndexForLba(target);
  if (!tocTracks[trackIndex].isAudio) return;
  requestedTrackIndex = trackIndex;
  requestedPlaybackLba = target;
  Serial.printf("Seek request: %s 5 seconds -> LBA %ld.\n",
                sectors < 0 ? "back" : "forward", (long)target);
  if (readPausedWaiting && botPhase == BotPhase::Idle) {
    readPausedWaiting = false;
    pauseKeepAlive = false;
    scsiCommandScheduled = false;
    startScsiCommand(ScsiCommand::ReadCd);
  }
}

static void queueUiCommand(UiCommand command) {
  if (uiCommandQueue != nullptr) {
    // A short, non-blocking send prevents UI input from delaying OLED refresh.
    xQueueSend(uiCommandQueue, &command, 0);
  }
}

static void scanUiButtons() {
  for (UiButton &button : uiButtons) updateButton(button);
  UiButton &prev = uiButtons[0];
  UiButton &play = uiButtons[1];
  UiButton &next = uiButtons[2];
  UiButton &seekBack = uiButtons[3];
  UiButton &stop = uiButtons[4];
  UiButton &seekFwd = uiButtons[5];

  if (prev.releaseEvent && !prev.longUsed)
    queueUiCommand(UiCommand::Prev);
  if (next.releaseEvent && !next.longUsed)
    queueUiCommand(UiCommand::Next);

  if (seekBack.pressEvent || seekBack.repeatEvent)
    queueUiCommand(UiCommand::SeekBack);
  if (seekFwd.pressEvent || seekFwd.repeatEvent)
    queueUiCommand(UiCommand::SeekForward);

  if (stop.pressEvent)
    queueUiCommand(UiCommand::Stop);
  if (play.releaseEvent && !play.longUsed)
    queueUiCommand(UiCommand::PlayPause);
}

// Called only by loop() on the USB/CD-control core.
static void processUiCommands() {
  UiCommand command;
  while (uiCommandQueue != nullptr &&
         xQueueReceive(uiCommandQueue, &command, 0) == pdTRUE) {
    switch (command) {
      case UiCommand::Prev:
        if (tocTrackCount)
          requestTrack(displayedTrackIndex > 0 ? displayedTrackIndex - 1 : 0);
        break;

      case UiCommand::Next:
        if (tocTrackCount)
          requestTrack(displayedTrackIndex + 1 < tocTrackCount
                           ? displayedTrackIndex + 1 : 0);
        break;

      case UiCommand::SeekBack:
        requestRelativeSeek(-5 * 75);
        break;

      case UiCommand::SeekForward:
        requestRelativeSeek(5 * 75);
        break;

      case UiCommand::Stop:
        stopPlayback();
        break;

      case UiCommand::PlayPause:
        if (playbackFinished || readCdFinished) {
          requestTrack(displayedTrackIndex);
        } else {
          playbackPaused = !playbackPaused;
          Serial.println(playbackPaused ? "Paused." : "Playing.");
          if (!playbackPaused && readPausedWaiting &&
              botPhase == BotPhase::Idle) {
            readPausedWaiting = false;
            pauseKeepAlive = false;
            scsiCommandScheduled = false;
            startScsiCommand(ScsiCommand::ReadCd);
          }
        }
        break;
    }
  }
}

static void publishUiSnapshot() {
  if (uiSnapshotQueue == nullptr) return;

  UiSnapshot snapshot = {};
  snapshot.status = playerStatus;
  snapshot.hasDisc = (tocTrackCount > 0);

  if (snapshot.hasDisc) {
    uint8_t idx = displayedTrackIndex;
    if (idx >= tocTrackCount) idx = tocTrackCount - 1;

    const int32_t start = tocTracks[idx].startLba;
    const int32_t end = (idx + 1 < tocTrackCount)
                            ? tocTracks[idx + 1].startLba : discLeadOutLba;
    const int32_t pos = constrain((int32_t)playbackPlayedLba, start, end);
    const int32_t duration = max(1L, end - start);
    snapshot.trackNumber = tocTracks[idx].number;
    snapshot.trackCount = tocTrackCount;
    snapshot.elapsedSeconds = pos > start ? (pos - start) / 75 : 0;
    snapshot.progressPercent =
        (uint32_t)(pos - start) * 100U / (uint32_t)duration;
  }

  // Length-one queue: only the newest display state matters.
  xQueueOverwrite(uiSnapshotQueue, &snapshot);
}

static const char *statusTextForUi(PlayerStatus status) {
  switch (status) {
    case PlayerStatus::WaitingDrive: return "WAITING FOR DRIVE";
    case PlayerStatus::CheckingDisc: return "CHECKING DRIVE";
    case PlayerStatus::WaitingDisc: return "INSERT DISC";
    case PlayerStatus::SpinningUp: return "SPINNING UP";
    case PlayerStatus::ReadingToc: return "READING TOC";
    case PlayerStatus::Buffering: return "BUFFERING";
    case PlayerStatus::Playing: return "PLAYING";
    case PlayerStatus::Paused: return "PAUSED";
    case PlayerStatus::Stopped: return "STOPPED";
    case PlayerStatus::Error: return "DRIVE ERROR";
  }
  return "UNKNOWN";
}

static void drawUi(const UiSnapshot &snapshot) {
  oled.clearBuffer();
  char line[32];

  oled.setFont(u8g2_font_6x12_tf);
  oled.drawStr(0, 11, statusTextForUi(snapshot.status));

  if (snapshot.hasDisc) {
    snprintf(line, sizeof(line), "TRACK %02u/%02u",
             snapshot.trackNumber, snapshot.trackCount);
    oled.drawStr(0, 27, line);

    snprintf(line, sizeof(line), "%02u:%02u",
             snapshot.elapsedSeconds / 60,
             snapshot.elapsedSeconds % 60);
    oled.drawStr(0, 40, line);

    oled.drawFrame(1, 44, 126, 8);
    const uint16_t width = (uint16_t)snapshot.progressPercent * 122U / 100U;
    if (width > 0) oled.drawBox(3, 46, width, 4);
  } else {
    oled.drawStr(0, 29, "NO AUDIO DISC");
  }

  oled.setFont(u8g2_font_5x8_tf);
  oled.drawStr(0, 63, "PRE PLAY NEXT -5 STOP +5");
  oled.sendBuffer();
}

// Core 0, low priority: button sampling and OLED only.
// It exchanges small messages with loop(); it never touches USB/SCSI state.
static void uiTask(void *) {
  UiSnapshot snapshot = {};
  uint32_t lastDraw = 0;

  for (;;) {
    scanUiButtons();

    UiSnapshot newest;
    if (xQueueReceive(uiSnapshotQueue, &newest, 0) == pdTRUE) {
      snapshot = newest;
    }

    const uint32_t now = millis();
    if (now - lastDraw >= 200) {
      lastDraw = now;
      drawUi(snapshot);
    }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\nESP32-S3 USB CD player (Wi-Fi/CDDB disabled)");
  Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN);
  Wire.setClock(400000);
  oled.begin();
  for (UiButton &button : uiButtons) {
    pinMode(button.pin, INPUT_PULLUP);
  }

  // UI queues: UI -> loop commands, loop -> UI display snapshot.
  uiCommandQueue = xQueueCreate(12, sizeof(UiCommand));
  uiSnapshotQueue = xQueueCreate(1, sizeof(UiSnapshot));
  if (uiCommandQueue == nullptr || uiSnapshotQueue == nullptr) {
    Serial.println("Could not create UI queues.");
    return;
  }

  startI2sAudio();

  // Core 0, priority 1. I2S task is priority 3 and can preempt this task.
  if (xTaskCreatePinnedToCore(uiTask, "cd_ui", 4096, nullptr, 1,
                              &uiTaskHandle, 0) != pdPASS) {
    Serial.println("Could not create UI task.");
    return;
  }

#ifdef USB_HOST_EN
  // ESP32-S3-USB-OTG board: route D+/D- to the HOST connector and enable
  // its current-limited VBUS path. Other ESP32-S3 boards do not define this.
  usbHostEnable(true);
  usbHostPower(USB_HOST_POWER_VBUS);
  delay(100);
#endif

  usb_host_config_t hostConfig = {};
  hostConfig.intr_flags = ESP_INTR_FLAG_LEVEL1;
  esp_err_t err = usb_host_install(&hostConfig);
  if (err != ESP_OK) {
    Serial.printf("usb_host_install failed: %s\n", esp_err_to_name(err));
    return;
  }

  usb_host_client_config_t clientConfig = {};
  clientConfig.is_synchronous = false;
  clientConfig.max_num_event_msg = 5;
  clientConfig.async.client_event_callback = handleClientEvent;
  err = usb_host_client_register(&clientConfig, &usbClient);
  if (err != ESP_OK) {
    Serial.printf("usb_host_client_register failed: %s\n",
                  esp_err_to_name(err));
    return;
  }

  Serial.println("USB Host ready. Connect the externally powered CD drive.");
}

void loop() {
  if (usbClient == nullptr) {
    delay(1000);
    return;
  }

  // Both the host library and this client must be serviced regularly.
  uint32_t eventFlags = 0;
  usb_host_lib_handle_events(1, &eventFlags);
  usb_host_client_handle_events(usbClient, 1);
  processUiCommands();
  publishUiSnapshot();

  if (autoStartTrackIndex >= 0 && botPhase == BotPhase::Idle) {
    const uint8_t next = autoStartTrackIndex;
    autoStartTrackIndex = -1;
    requestTrack(next);
  }

  if (playerStatus == PlayerStatus::Stopped && stoppedMediaPoll &&
      botPhase == BotPhase::Idle && !scsiCommandScheduled &&
      usbDevice != nullptr) {
    scheduleScsiCommand(ScsiCommand::TestUnitReady, 1000);
  }

  // A tray-open/reset sequence can occasionally abort an early INQUIRY or
  // BOT status transfer. If that leaves CHECKING DISC with no command in
  // flight, resume with TEST UNIT READY instead of displaying it forever.
  if (playerStatus == PlayerStatus::CheckingDisc &&
      botPhase == BotPhase::Idle && !scsiCommandScheduled &&
      usbDevice != nullptr && botTransfer != nullptr) {
    Serial.println("Recovering stalled disc check with TEST UNIT READY...");
    scheduleScsiCommand(ScsiCommand::TestUnitReady, 500);
  }

  if (scsiCommandScheduled && botPhase == BotPhase::Idle &&
      usbDevice != nullptr &&
      (int32_t)(millis() - scsiCommandDueAt) >= 0) {
    scsiCommandScheduled = false;
    startScsiCommand(scheduledScsiCommand);
  }
  delay(1);
}
