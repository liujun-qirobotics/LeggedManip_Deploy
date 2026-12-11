#include <onnxruntime_cxx_api.h>
#include <array>
#include <cmath>
#include <cstdio>
#include <exception>
#include <vector>
int main(int argc, char** argv) {
  if (argc != 2) { std::fprintf(stderr, "Usage: %s policy.onnx\n", argv[0]); return 2; }
  try {
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "policy_probe");
    Ort::SessionOptions options; options.SetIntraOpNumThreads(1);
    Ort::Session session(env, argv[1], options);
    if (session.GetInputCount() != 1 || session.GetOutputCount() != 1) throw std::runtime_error("Expected one input and one output");
    auto in_type = session.GetInputTypeInfo(0);
    auto out_type = session.GetOutputTypeInfo(0);
    auto in = in_type.GetTensorTypeAndShapeInfo();
    auto out = out_type.GetTensorTypeAndShapeInfo();
    if (in.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT || out.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT || in.GetShape() != std::vector<int64_t>{1,210} || out.GetShape() != std::vector<int64_t>{1,18}) throw std::runtime_error("Expected float input [1,210] and output [1,18]");
    Ort::AllocatorWithDefaultOptions allocator;
    auto input_name = session.GetInputNameAllocated(0, allocator);
    auto output_name = session.GetOutputNameAllocated(0, allocator);
    std::array<float,210> values{}; std::array<int64_t,2> shape{1,210};
    auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    auto tensor = Ort::Value::CreateTensor<float>(memory, values.data(), values.size(), shape.data(), shape.size());
    const char* inputs[] = {input_name.get()}; const char* outputs[] = {output_name.get()};
    auto result = session.Run(Ort::RunOptions{nullptr}, inputs, &tensor, 1, outputs, 1);
    for (std::size_t i=0; i<18; ++i) if (!std::isfinite(result[0].GetTensorData<float>()[i])) throw std::runtime_error("Non-finite output");
    std::printf("ONNX Runtime %s: %s [1,210] -> %s [1,18], zero-input inference OK\n", OrtGetApiBase()->GetVersionString(), inputs[0], outputs[0]);
  } catch (const std::exception& e) { std::fprintf(stderr, "Policy probe failed: %s\n", e.what()); return 1; }
}
