#pragma once
// Vosk C API 的最小声明。运行库来自 micromamba ros 环境里的
// python3.12/site-packages/vosk/libvosk.so；上游头文件未随 wheel 发布，
// 这里只声明本项目用到的符号（与 libvosk 的稳定 C ABI 一致）。
extern "C" {

struct VoskModel;
struct VoskRecognizer;

VoskModel *vosk_model_new(const char *model_path);
void vosk_model_free(VoskModel *model);
VoskRecognizer *vosk_recognizer_new(VoskModel *model, float sample_rate);
void vosk_recognizer_free(VoskRecognizer *recognizer);
int vosk_recognizer_accept_waveform(VoskRecognizer *recognizer,
                                    const char *data, int length);
const char *vosk_recognizer_result(VoskRecognizer *recognizer);
const char *vosk_recognizer_partial_result(VoskRecognizer *recognizer);
const char *vosk_recognizer_final_result(VoskRecognizer *recognizer);
void vosk_set_log_level(int level);

}  // extern "C"
