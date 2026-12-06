/*
 * Copyright 2022 Google LLC
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef LIBS_TPU_EDGETPU_EXECUTABLE_H_
#define LIBS_TPU_EDGETPU_EXECUTABLE_H_

#include <cstdlib>
#include <cstring>
#include <map>

#include "libs/tpu/edgetpu_driver.h"
#include "libs/tpu/executable_generated.h"
#include "third_party/tflite-micro/tensorflow/lite/c/common.h"

namespace coralmicro {

class OutputLayer {
 public:
  // EXP-s283: the raw output buffer comes from the application's fast pool
  // (coralmicro_tpu_output_pool, edgetpu_executable.cc) when it fits, else
  // from the heap as before.
  explicit OutputLayer(const platforms::darwinn::Layer* layer);
  ~OutputLayer();
  OutputLayer(const OutputLayer&) = delete;
  OutputLayer& operator=(const OutputLayer&) = delete;
  uint8_t* output_buffer() { return output_buffer_; }
  // sentai diag: the size of the heap buffer actually allocated (must be >=
  // the output bulk-IN DMA size or GetOutputs overflows it).
  uint32_t alloc_size() const {
    return output_layer_->size_bytes() *
           output_layer_->execution_count_per_inference();
  }
  uint32_t raw_size_bytes() const { return output_layer_->size_bytes(); }
  int exec_count() const {
    return output_layer_->execution_count_per_inference();
  }

  static bool SignedDataType(platforms::darwinn::DataType type);
  static void TransformSignedDataType(uint8_t* buffer, int buffer_size,
                                      int data_type_size, int x_dim, int y_dim,
                                      int z_dim);
  void Relayout(uint8_t* dest) const;
  void TransformSignedDataType(uint8_t* buffer, int buffer_size) const;

 private:
  struct YBufferIndex {
    // Holds the linearized tile ID for a given y value.
    int y_linearized_tile_id;
    // Holds local offset within a data chunk returned by a given tile.
    int local_y_coordinate;
  };
  YBufferIndex GetYBufferIndex(int y) const;
  int GetBufferIndex(int y, int x, int z) const;
  int GetBufferIndex(const YBufferIndex& y_buffer_index, int x, int z) const;

  int execution_count_per_inference() const {
    return output_layer_->execution_count_per_inference();
  }
  int ActualSizeBytes() const {
    const int num_elements = x_dim() * y_dim() * z_dim();
    return num_elements * DataTypeSize() * execution_count_per_inference();
  }

  int PaddedSizeBytes() const {
    return output_layer_->size_bytes() * execution_count_per_inference();
  }

  int DataTypeSize() const;
  bool SignedDataType() const;
  int x_dim() const { return output_layer_->x_dim(); }
  int y_dim() const { return output_layer_->y_dim(); }
  int z_dim() const { return output_layer_->z_dim(); }

  const platforms::darwinn::Layer* output_layer_;
  uint8_t* output_buffer_ = nullptr;             // pool or heap_buffer_.get()
  std::unique_ptr<uint8_t[]> heap_buffer_;       // owns the buffer when the pool did not fit
  bool from_pool_ = false;
  std::unique_ptr<int[]> active_tile_x_sizes_;
};

class EdgeTpuExecutable {
 public:
  explicit EdgeTpuExecutable(const platforms::darwinn::Executable* exe);
  ~EdgeTpuExecutable();
  EdgeTpuExecutable(const EdgeTpuExecutable&) = delete;
  EdgeTpuExecutable& operator=(const EdgeTpuExecutable&) = delete;

  TfLiteStatus Invoke(const TpuDriver& tpu_driver, TfLiteContext* context,
                      TfLiteNode* node);

  // Reserve, via the TFLM tensor arena, the host scratch buffer this
  // executable needs for activation spill (BASE_ADDRESS_SCRATCH DMAs).
  // Must be called in the op Prepare stage (RequestScratchBufferInArena is
  // Prepare-only); Invoke fetches the pointer with GetScratchBuffer.  A
  // no-op for executables whose scratch_size_bytes() is 0 (the common case
  // -- only models too wide to keep intermediate activations on-chip spill).
  TfLiteStatus PrepareScratch(TfLiteContext* context);

  uint64_t ParameterCachingToken() const {
    return executable_->parameter_caching_token();
  }

 private:
  const platforms::darwinn::Executable* executable_;
  // Arena scratch-buffer index from RequestScratchBufferInArena (Prepare),
  // -1 when this executable needs no scratch.  Resolved to a pointer in
  // Invoke via TfLiteContext::GetScratchBuffer.
  int scratch_buffer_idx_ = -1;

  struct Less {
    bool operator()(const char* a, const char* b) const {
      return std::strcmp(a, b) < 0;
    }
  };
  std::map<const char*, OutputLayer*, Less> output_layers_;
};

}  // namespace coralmicro

#endif  // LIBS_TPU_EDGETPU_EXECUTABLE_H_
