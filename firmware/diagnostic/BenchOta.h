#pragma once

namespace bench {
bool configureOtaKey(const char *hex);
bool otaKeyConfigured();
void serviceOta(bool (*prepare)(), void (*finishFailed)());
}
