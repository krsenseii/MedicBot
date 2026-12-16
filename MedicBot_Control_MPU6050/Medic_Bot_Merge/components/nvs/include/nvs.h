#ifndef NVS_H
#define NVS_H

#define DEFAULT_STA_SSID "MedicBot"
#define DEFAULT_STA_PASS "MedicBot123"

void get_saved_credentials(char *ssid, char *pass);
// void save_credentials(const char *ssid, const char *pass);

#endif // NVS_H