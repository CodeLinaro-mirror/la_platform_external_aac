/*
 * Copyright (C) 2026 The Android Open Source Project
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <cmath>
#include <numeric>
#include <vector>

#include <gtest/gtest.h>
#include "aacdecoder_lib.h"
#include "aacenc_lib.h"
#include "psdec.h"

// This test verifies the fix for a Use-After-Free (UAF) / Double Free vulnerability
// in CreatePsDec reset branch.
// The vulnerability occurs when CreatePsDec is called to reset an open instance
// (i.e., *h_PS_DEC is not NULL), and subsequently fails.
// Prior to the fix, CreatePsDec would delete the PS decoder handle but not nullify
// the caller's pointer, leading to a dangling pointer.
// This test calls CreatePsDec directly to bypass other SBR decoder checks.
TEST(LibSbrDecTest, CreatePsDecResetUAF) {
  HANDLE_PS_DEC handle = nullptr;

  // 1. First call: Allocate and initialize PS dec successfully with 1024 samples.
  int err = CreatePsDec(&handle, 1024);
  ASSERT_EQ(err, 0);
  ASSERT_NE(handle, nullptr);

  // 2. Second call: Reset with invalid samples (512) to force failure.
  // Since 'handle' is not null, this triggers the reset path.
  err = CreatePsDec(&handle, 512);
  EXPECT_NE(err, 0);

  // If the patch is NOT applied:
  // - CreatePsDec already called DeletePsDec internally, freeing the memory.
  // - But 'handle' was not nullified, so it is dangling.
  // - The following DeletePsDec call will attempt to free it again (double free -> crash).
  //
  // If the patch IS applied:
  // - CreatePsDec did NOT free the memory because it was not locally allocated.
  // - 'handle' is still valid.
  // - The following DeletePsDec call will safely free it and set 'handle' to nullptr.
  if (handle != nullptr) {
    DeletePsDec(&handle);
  }

  EXPECT_EQ(handle, nullptr);
}


// Test fixture for validating DRC parameter configuration via
// aacDecoder_SetParam. Verifies that parameter setter APIs strictly enforce
// valid ranges and return AAC_DEC_SET_PARAM_FAIL on out-of-range inputs without
// corrupting decoder internal state.
class AacDrcParamValidationTest : public ::testing::Test {
 protected:
  void SetUp() override {
    mHandle = aacDecoder_Open(TT_MP4_RAW, 1);
    ASSERT_NE(mHandle, nullptr);
  }

  void TearDown() override {
    if (mHandle != nullptr) {
      aacDecoder_Close(mHandle);
      mHandle = nullptr;
    }
  }

  HANDLE_AACDECODER mHandle = nullptr;
};

// Verifies AAC_UNIDRC_SET_EFFECT parameter validation.
// Valid effect type values are -1 (disabled/off) through 6 (custom effect
// modes). Values outside [-1, 6] must be rejected with AAC_DEC_SET_PARAM_FAIL.
TEST_F(AacDrcParamValidationTest, SetDrcEffectType) {
  for (int effect = -1; effect <= 6; ++effect) {
    AAC_DECODER_ERROR err =
        aacDecoder_SetParam(mHandle, AAC_UNIDRC_SET_EFFECT, effect);
    EXPECT_EQ(err, AAC_DEC_OK) << "Failed for valid effect type: " << effect;
  }

  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_UNIDRC_SET_EFFECT, -2),
            AAC_DEC_SET_PARAM_FAIL);
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_UNIDRC_SET_EFFECT, 7),
            AAC_DEC_SET_PARAM_FAIL);
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_UNIDRC_SET_EFFECT, 100),
            AAC_DEC_SET_PARAM_FAIL);
}

// Verifies AAC_UNIDRC_ALBUM_MODE parameter validation.
// Valid values are 0 (album mode disabled) and 1 (album mode enabled).
TEST_F(AacDrcParamValidationTest, SetDrcAlbumMode) {
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_UNIDRC_ALBUM_MODE, 0), AAC_DEC_OK);
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_UNIDRC_ALBUM_MODE, 1), AAC_DEC_OK);

  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_UNIDRC_ALBUM_MODE, -1),
            AAC_DEC_SET_PARAM_FAIL);
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_UNIDRC_ALBUM_MODE, 2),
            AAC_DEC_SET_PARAM_FAIL);
}

// Verifies AAC_DRC_REFERENCE_LEVEL parameter validation.
// Valid target reference levels represent target loudness in -0.25 dB
// increments:
// - Negative values (e.g. -1) indicate loudness normalization is disabled.
// - Values in [40, 127] correspond to target levels between -10.0 dB and -31.75
// dB.
// - Values in [0, 39] and > 127 are invalid and must return
// AAC_DEC_SET_PARAM_FAIL.
TEST_F(AacDrcParamValidationTest, SetDrcReferenceLevel) {
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_REFERENCE_LEVEL, -1),
            AAC_DEC_OK);
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_REFERENCE_LEVEL, -2),
            AAC_DEC_OK);
  for (int level = 40; level <= 127; level += 10) {
    EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_REFERENCE_LEVEL, level),
              AAC_DEC_OK)
        << "Failed for level: " << level;
  }
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_REFERENCE_LEVEL, 127),
            AAC_DEC_OK);

  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_REFERENCE_LEVEL, 0),
            AAC_DEC_SET_PARAM_FAIL);
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_REFERENCE_LEVEL, 39),
            AAC_DEC_SET_PARAM_FAIL);
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_REFERENCE_LEVEL, 128),
            AAC_DEC_SET_PARAM_FAIL);
}

// Verifies AAC_DRC_ATTENUATION_FACTOR and AAC_DRC_BOOST_FACTOR parameter
// validation. Scaling factors are expressed as fixed-point values where 0 = 0%
// scaling and 127 = 100% scaling. Values outside [0, 127] must be rejected.
TEST_F(AacDrcParamValidationTest, SetDrcAttenuationAndBoostFactor) {
  for (int factor = 0; factor <= 127; factor += 16) {
    EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_ATTENUATION_FACTOR, factor),
              AAC_DEC_OK);
    EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_BOOST_FACTOR, factor),
              AAC_DEC_OK);
  }
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_ATTENUATION_FACTOR, 127),
            AAC_DEC_OK);
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_BOOST_FACTOR, 127),
            AAC_DEC_OK);

  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_ATTENUATION_FACTOR, -1),
            AAC_DEC_SET_PARAM_FAIL);
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_ATTENUATION_FACTOR, 128),
            AAC_DEC_SET_PARAM_FAIL);
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_BOOST_FACTOR, -1),
            AAC_DEC_SET_PARAM_FAIL);
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_BOOST_FACTOR, 128),
            AAC_DEC_SET_PARAM_FAIL);
}

// Verifies AAC_DRC_HEAVY_COMPRESSION parameter validation.
// Valid values are 0 (disabled) and 1 (enabled).
TEST_F(AacDrcParamValidationTest, SetDrcHeavyCompression) {
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_HEAVY_COMPRESSION, 0),
            AAC_DEC_OK);
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_HEAVY_COMPRESSION, 1),
            AAC_DEC_OK);

  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_HEAVY_COMPRESSION, -1),
            AAC_DEC_SET_PARAM_FAIL);
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_DRC_HEAVY_COMPRESSION, 2),
            AAC_DEC_SET_PARAM_FAIL);
}

// Verifies AAC_PCM_MAX_OUTPUT_CHANNELS parameter validation.
// Supports downmixing and output channel limits for mono (1), stereo (2), 5.1
// (6), and 7.1 (8).
TEST_F(AacDrcParamValidationTest, SetPcmMaxOutputChannels) {
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_PCM_MAX_OUTPUT_CHANNELS, 1),
            AAC_DEC_OK);
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_PCM_MAX_OUTPUT_CHANNELS, 2),
            AAC_DEC_OK);
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_PCM_MAX_OUTPUT_CHANNELS, 6),
            AAC_DEC_OK);
  EXPECT_EQ(aacDecoder_SetParam(mHandle, AAC_PCM_MAX_OUTPUT_CHANNELS, 8),
            AAC_DEC_OK);
}

struct EncodedStream {
  std::vector<uint8_t> conf;
  std::vector<std::vector<uint8_t>> frames;
  int sampleRate = 48000;
  int numChannels = 2;
};

// Generates synthetic PCM sine wave audio and encodes it into raw AAC frames
// using the built-in libFraunhoferAAC encoder. This provides reproducible,
// self-contained bitstreams without external test vector file dependencies.
static EncodedStream encodeSineWave(int sampleRate, int numChannels,
                                    int numFrames,
                                    AUDIO_OBJECT_TYPE aot = AOT_AAC_LC) {
  EncodedStream result;
  result.sampleRate = sampleRate;
  result.numChannels = numChannels;

  HANDLE_AACENCODER hEncoder = nullptr;
  AACENC_ERROR encErr = aacEncOpen(&hEncoder, 0, numChannels);
  EXPECT_EQ(encErr, AACENC_OK);
  if (encErr != AACENC_OK || !hEncoder) return result;

  CHANNEL_MODE chMode = (numChannels == 1) ? MODE_1 : MODE_2;
  aacEncoder_SetParam(hEncoder, AACENC_AOT, aot);
  aacEncoder_SetParam(hEncoder, AACENC_SAMPLERATE, sampleRate);
  aacEncoder_SetParam(hEncoder, AACENC_CHANNELMODE, chMode);
  aacEncoder_SetParam(hEncoder, AACENC_BITRATE, numChannels * 64000);
  aacEncoder_SetParam(hEncoder, AACENC_TRANSMUX, TT_MP4_RAW);

  encErr = aacEncEncode(hEncoder, nullptr, nullptr, nullptr, nullptr);
  EXPECT_EQ(encErr, AACENC_OK);

  AACENC_InfoStruct encInfo;
  aacEncInfo(hEncoder, &encInfo);
  result.conf.assign(encInfo.confBuf, encInfo.confBuf + encInfo.confSize);

  int frameSize = encInfo.frameLength;
  std::vector<INT_PCM> pcmInput(frameSize * numChannels);

  // Generate 440 Hz sine wave
  double freq = 440.0;
  for (int f = 0; f < numFrames; ++f) {
    for (int i = 0; i < frameSize; ++i) {
      double t = static_cast<double>(f * frameSize + i) /
                 static_cast<double>(sampleRate);
      int16_t sample =
          static_cast<int16_t>(16384.0 * std::sin(2.0 * M_PI * freq * t));
      for (int c = 0; c < numChannels; ++c) {
        pcmInput[i * numChannels + c] = sample;
      }
    }

    AACENC_BufDesc inBufDesc = {0};
    AACENC_BufDesc outBufDesc = {0};
    AACENC_InArgs inArgs = {0};
    AACENC_OutArgs outArgs = {0};

    void* inBuffer = pcmInput.data();
    int inBufferId = IN_AUDIO_DATA;
    int inBufferSize = pcmInput.size() * sizeof(INT_PCM);
    int inElementSize = sizeof(INT_PCM);
    inBufDesc.numBufs = 1;
    inBufDesc.bufs = &inBuffer;
    inBufDesc.bufferIdentifiers = &inBufferId;
    inBufDesc.bufSizes = &inBufferSize;
    inBufDesc.bufElSizes = &inElementSize;

    std::vector<uint8_t> outBuffer(8192);
    void* outBufferPtr = outBuffer.data();
    int outBufferId = OUT_BITSTREAM_DATA;
    int outBufferSize = outBuffer.size();
    int outElementSize = 1;
    outBufDesc.numBufs = 1;
    outBufDesc.bufs = &outBufferPtr;
    outBufDesc.bufferIdentifiers = &outBufferId;
    outBufDesc.bufSizes = &outBufferSize;
    outBufDesc.bufElSizes = &outElementSize;

    inArgs.numInSamples = pcmInput.size();

    encErr = aacEncEncode(hEncoder, &inBufDesc, &outBufDesc, &inArgs, &outArgs);
    EXPECT_EQ(encErr, AACENC_OK);

    if (outArgs.numOutBytes > 0) {
      result.frames.emplace_back(outBuffer.begin(),
                                 outBuffer.begin() + outArgs.numOutBytes);
    }
  }

  // Flush encoder delayed frames
  AACENC_InArgs inArgs = {0};
  AACENC_OutArgs outArgs = {0};
  inArgs.numInSamples = -1;
  std::vector<uint8_t> outBuffer(8192);
  void* outBufferPtr = outBuffer.data();
  int outBufferId = OUT_BITSTREAM_DATA;
  int outBufferSize = outBuffer.size();
  int outElementSize = 1;
  AACENC_BufDesc outBufDesc = {0};
  outBufDesc.numBufs = 1;
  outBufDesc.bufs = &outBufferPtr;
  outBufDesc.bufferIdentifiers = &outBufferId;
  outBufDesc.bufSizes = &outBufferSize;
  outBufDesc.bufElSizes = &outElementSize;

  while (true) {
    encErr = aacEncEncode(hEncoder, nullptr, &outBufDesc, &inArgs, &outArgs);
    if (encErr != AACENC_OK || outArgs.numOutBytes == 0) break;
    result.frames.emplace_back(outBuffer.begin(),
                               outBuffer.begin() + outArgs.numOutBytes);
  }

  aacEncClose(&hEncoder);
  return result;
}

// Calculates the root-mean-square (RMS) energy across decoded 16-bit PCM
// samples. Used to verify that decoded audio is non-silent and contains valid
// acoustic energy.
static double calculateRms(const int16_t* samples, size_t count) {
  if (count == 0) return 0.0;
  double sumSq = 0.0;
  for (size_t i = 0; i < count; ++i) {
    double s = static_cast<double>(samples[i]);
    sumSq += s * s;
  }
  return std::sqrt(sumSq / static_cast<double>(count));
}

// Verifies continuous AAC-LC stereo decoding when DRC parameters (target
// reference level, attenuation factor, boost factor, effect type) are updated
// dynamically on each frame during playback.
//
// Root Cause Context (b/552767821):
// When standard AAC bitstreams without embedded MPEG-D DRC coefficients are
// decoded, startSelectionProcess() in libDRCdec must not propagate
// configuration errors to the core decoder. If startSelectionProcess() returns
// an error code on missing DRC data, aacDecoder_DecodeFrame() returns
// AAC_DEC_UNKNOWN (0x5), which causes downstream Codec2 components
// (C2SoftAacDec) to zero out output buffers, producing complete silence.
//
// This test asserts that all frames decode successfully and produce non-silent
// PCM audio (RMS > 500).
TEST(AacDecodeDrcFunctionalTest, DecodeAacLcStereoWithDynamicDrc) {
  EncodedStream stream = encodeSineWave(48000, 2, 20, AOT_AAC_LC);
  ASSERT_FALSE(stream.conf.empty());
  ASSERT_GE(stream.frames.size(), 10u);

  HANDLE_AACDECODER handle = aacDecoder_Open(TT_MP4_RAW, 1);
  ASSERT_NE(handle, nullptr);

  // Set initial AudioSpecificConfig (CSD)
  UCHAR* confPtr[1] = {stream.conf.data()};
  UINT confLen[1] = {static_cast<UINT>(stream.conf.size())};
  AAC_DECODER_ERROR err = aacDecoder_ConfigRaw(handle, confPtr, confLen);
  ASSERT_EQ(err, AAC_DEC_OK);

  INT_PCM outBuffer[2048 * 8];
  int framesDecoded = 0;
  double totalRms = 0.0;

  for (size_t f = 0; f < stream.frames.size(); ++f) {
    // Dynamic per-frame DRC adjustments simulating framework playback audio
    // policies
    int targetRef = 40 + (f % 80);     // Target level between -10 dB and -30 dB
    int attFactor = (f * 13) % 128;    // Changing attenuation
    int boostFactor = (f * 17) % 128;  // Changing boost
    int effectType = (f % 7);          // Toggling effect types (0..6)

    aacDecoder_SetParam(handle, AAC_UNIDRC_SET_EFFECT, effectType);
    aacDecoder_SetParam(handle, AAC_UNIDRC_ALBUM_MODE, f % 2);
    aacDecoder_SetParam(handle, AAC_PCM_MAX_OUTPUT_CHANNELS, 2);
    aacDecoder_SetParam(handle, AAC_DRC_REFERENCE_LEVEL, targetRef);
    aacDecoder_SetParam(handle, AAC_DRC_ATTENUATION_FACTOR, attFactor);
    aacDecoder_SetParam(handle, AAC_DRC_BOOST_FACTOR, boostFactor);

    UCHAR* frameData[1] = {stream.frames[f].data()};
    UINT frameLen[1] = {static_cast<UINT>(stream.frames[f].size())};
    UINT bytesValid[1] = {frameLen[0]};

    err = aacDecoder_Fill(handle, frameData, frameLen, bytesValid);
    ASSERT_EQ(err, AAC_DEC_OK);

    err = aacDecoder_DecodeFrame(handle, outBuffer,
                                 sizeof(outBuffer) / sizeof(outBuffer[0]), 0);
    if (err == AAC_DEC_OK) {
      CStreamInfo* info = aacDecoder_GetStreamInfo(handle);
      ASSERT_NE(info, nullptr);
      size_t sampleCount = info->frameSize * info->numChannels;
      ASSERT_GT(sampleCount, 0u);

      double frameRms = calculateRms(outBuffer, sampleCount);
      totalRms += frameRms;
      framesDecoded++;
    } else if (err != AAC_DEC_NOT_ENOUGH_BITS) {
      FAIL() << "Decode failed on frame " << f << " with error: 0x" << std::hex
             << err;
    }
  }

  EXPECT_GT(framesDecoded, 5);
  // Audio must NOT be silent (total RMS must be significantly above 0)
  EXPECT_GT(totalRms / framesDecoded, 500.0)
      << "Audio output was muted or silent!";

  aacDecoder_Close(handle);
}

// Verifies mono AAC-LC decoding with static DRC parameters (night mode, boosted
// compression) produces valid non-zero audio output.
TEST(AacDecodeDrcFunctionalTest, DecodeAacLcMonoWithDrc) {
  EncodedStream stream = encodeSineWave(44100, 1, 15, AOT_AAC_LC);
  ASSERT_FALSE(stream.conf.empty());

  HANDLE_AACDECODER handle = aacDecoder_Open(TT_MP4_RAW, 1);
  ASSERT_NE(handle, nullptr);

  UCHAR* confPtr[1] = {stream.conf.data()};
  UINT confLen[1] = {static_cast<UINT>(stream.conf.size())};
  ASSERT_EQ(aacDecoder_ConfigRaw(handle, confPtr, confLen), AAC_DEC_OK);

  INT_PCM outBuffer[2048 * 8];
  int framesDecoded = 0;
  double totalRms = 0.0;

  for (size_t f = 0; f < stream.frames.size(); ++f) {
    aacDecoder_SetParam(handle, AAC_UNIDRC_SET_EFFECT, 1);  // Night mode
    aacDecoder_SetParam(handle, AAC_DRC_REFERENCE_LEVEL, 64);
    aacDecoder_SetParam(handle, AAC_DRC_ATTENUATION_FACTOR, 127);
    aacDecoder_SetParam(handle, AAC_DRC_BOOST_FACTOR, 127);

    UCHAR* frameData[1] = {stream.frames[f].data()};
    UINT frameLen[1] = {static_cast<UINT>(stream.frames[f].size())};
    UINT bytesValid[1] = {frameLen[0]};

    ASSERT_EQ(aacDecoder_Fill(handle, frameData, frameLen, bytesValid),
              AAC_DEC_OK);

    AAC_DECODER_ERROR err = aacDecoder_DecodeFrame(
        handle, outBuffer, sizeof(outBuffer) / sizeof(outBuffer[0]), 0);
    if (err == AAC_DEC_OK) {
      CStreamInfo* info = aacDecoder_GetStreamInfo(handle);
      size_t sampleCount = info->frameSize * info->numChannels;
      totalRms += calculateRms(outBuffer, sampleCount);
      framesDecoded++;
    }
  }

  EXPECT_GT(framesDecoded, 5);
  EXPECT_GT(totalRms / framesDecoded, 500.0) << "Mono AAC-LC output was muted!";

  aacDecoder_Close(handle);
}

// Verifies that decoding operates properly across all supported DRC effect
// types (0..6) without causing stream decode aborts or audio muting.
TEST(AacDecodeDrcFunctionalTest, DecodeWithAllDrcEffectTypes) {
  EncodedStream stream = encodeSineWave(48000, 2, 25, AOT_AAC_LC);
  ASSERT_FALSE(stream.conf.empty());

  for (int effect = 0; effect <= 6; ++effect) {
    HANDLE_AACDECODER handle = aacDecoder_Open(TT_MP4_RAW, 1);
    ASSERT_NE(handle, nullptr);

    UCHAR* confPtr[1] = {stream.conf.data()};
    UINT confLen[1] = {static_cast<UINT>(stream.conf.size())};
    ASSERT_EQ(aacDecoder_ConfigRaw(handle, confPtr, confLen), AAC_DEC_OK);

    aacDecoder_SetParam(handle, AAC_UNIDRC_SET_EFFECT, effect);
    aacDecoder_SetParam(handle, AAC_DRC_REFERENCE_LEVEL, 64);

    INT_PCM outBuffer[2048 * 8];
    int framesDecoded = 0;
    double totalRms = 0.0;

    for (size_t f = 0; f < stream.frames.size(); ++f) {
      UCHAR* frameData[1] = {stream.frames[f].data()};
      UINT frameLen[1] = {static_cast<UINT>(stream.frames[f].size())};
      UINT bytesValid[1] = {frameLen[0]};

      ASSERT_EQ(aacDecoder_Fill(handle, frameData, frameLen, bytesValid),
                AAC_DEC_OK);
      AAC_DECODER_ERROR err = aacDecoder_DecodeFrame(
          handle, outBuffer, sizeof(outBuffer) / sizeof(outBuffer[0]), 0);
      if (err == AAC_DEC_OK) {
        CStreamInfo* info = aacDecoder_GetStreamInfo(handle);
        totalRms +=
            calculateRms(outBuffer, info->frameSize * info->numChannels);
        framesDecoded++;
      }
    }

    EXPECT_GT(framesDecoded, 5)
        << "Failed to decode frames with effect type " << effect;
    EXPECT_GT(totalRms / framesDecoded, 500.0)
        << "Output silent with effect type " << effect;

    aacDecoder_Close(handle);
  }
}

// Verifies graceful decoder fallback when corrupted, incomplete, or empty
// MPEG-D DRC configuration boxes ('udrc') are supplied via raw config
// injection. The decoder must ignore the invalid DRC box and continue decoding
// base audio.
TEST(AacDecodeDrcFunctionalTest, DecodeWithCorruptedOrEmptyDrcConfigBox) {
  EncodedStream stream = encodeSineWave(48000, 2, 10, AOT_AAC_LC);
  ASSERT_FALSE(stream.conf.empty());

  HANDLE_AACDECODER handle = aacDecoder_Open(TT_MP4_RAW, 1);
  ASSERT_NE(handle, nullptr);

  // Set initial CSD
  UCHAR* confPtr[1] = {stream.conf.data()};
  UINT confLen[1] = {static_cast<UINT>(stream.conf.size())};
  ASSERT_EQ(aacDecoder_ConfigRaw(handle, confPtr, confLen), AAC_DEC_OK);

  // Inject empty/corrupted uniDrcConfig box ('udrc')
  UCHAR emptyDrcBox[12] = {
      0x00, 0x00, 0x00, 0x0C,  // box size = 12
      'u',  'd',  'r',  'c',   // fourcc
      0x00, 0x00, 0x00, 0x00   // payload
  };
  UCHAR* drcBoxPtr[1] = {emptyDrcBox};
  UINT drcBoxLen[1] = {sizeof(emptyDrcBox)};
  aacDecoder_ConfigRaw(handle, drcBoxPtr, drcBoxLen);

  // Enable DRC parameters
  aacDecoder_SetParam(handle, AAC_UNIDRC_SET_EFFECT, 1);
  aacDecoder_SetParam(handle, AAC_DRC_REFERENCE_LEVEL, 64);
  aacDecoder_SetParam(handle, AAC_DRC_ATTENUATION_FACTOR, 127);

  // Verify that audio frames decode cleanly without silence substitution
  INT_PCM outBuffer[2048 * 8];
  int framesDecoded = 0;
  double totalRms = 0.0;

  for (size_t f = 0; f < stream.frames.size(); ++f) {
    UCHAR* frameData[1] = {stream.frames[f].data()};
    UINT frameLen[1] = {static_cast<UINT>(stream.frames[f].size())};
    UINT bytesValid[1] = {frameLen[0]};

    ASSERT_EQ(aacDecoder_Fill(handle, frameData, frameLen, bytesValid),
              AAC_DEC_OK);
    AAC_DECODER_ERROR err = aacDecoder_DecodeFrame(
        handle, outBuffer, sizeof(outBuffer) / sizeof(outBuffer[0]), 0);
    if (err == AAC_DEC_OK) {
      CStreamInfo* info = aacDecoder_GetStreamInfo(handle);
      totalRms += calculateRms(outBuffer, info->frameSize * info->numChannels);
      framesDecoded++;
    }
  }

  EXPECT_GT(framesDecoded, 3);
  EXPECT_GT(totalRms / framesDecoded, 500.0)
      << "Output muted after corrupted DRC box!";

  aacDecoder_Close(handle);
}

// Verifies decoder resilience across repeated transport buffer flushes
// (AAC_TPDEC_CLEAR_BUFFER) and parameter resets, simulating player seeks and
// track switches.
TEST(AacDecodeDrcFunctionalTest, DecodeWithRepeatedFlushAndReset) {
  EncodedStream stream = encodeSineWave(48000, 2, 20, AOT_AAC_LC);
  ASSERT_FALSE(stream.conf.empty());

  HANDLE_AACDECODER handle = aacDecoder_Open(TT_MP4_RAW, 1);
  ASSERT_NE(handle, nullptr);

  UCHAR* confPtr[1] = {stream.conf.data()};
  UINT confLen[1] = {static_cast<UINT>(stream.conf.size())};
  ASSERT_EQ(aacDecoder_ConfigRaw(handle, confPtr, confLen), AAC_DEC_OK);

  INT_PCM outBuffer[2048 * 8];
  int framesDecoded = 0;

  for (size_t f = 0; f < stream.frames.size(); ++f) {
    if (f % 5 == 0) {
      // Simulate seek / buffer flush in media framework
      aacDecoder_SetParam(handle, AAC_TPDEC_CLEAR_BUFFER, 1);
      aacDecoder_SetParam(handle, AAC_DRC_REFERENCE_LEVEL, 64);
      aacDecoder_SetParam(handle, AAC_UNIDRC_SET_EFFECT, (f % 3));
    }

    UCHAR* frameData[1] = {stream.frames[f].data()};
    UINT frameLen[1] = {static_cast<UINT>(stream.frames[f].size())};
    UINT bytesValid[1] = {frameLen[0]};

    ASSERT_EQ(aacDecoder_Fill(handle, frameData, frameLen, bytesValid),
              AAC_DEC_OK);
    AAC_DECODER_ERROR err = aacDecoder_DecodeFrame(
        handle, outBuffer, sizeof(outBuffer) / sizeof(outBuffer[0]), 0);
    if (err == AAC_DEC_OK) {
      framesDecoded++;
    }
  }

  EXPECT_GT(framesDecoded, 5);
  aacDecoder_Close(handle);
}
