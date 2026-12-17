// WiFi CLI: black box download and firmware updates over one TCP port. See wifi_cli.cpp.
#ifndef WIFI_CLI_HPP
#define WIFI_CLI_HPP

void wifi_cli_init(void);  // joins the WiFi (needs src/secrets.h)
void wifi_cli_poll(void);  // serves the CLI; called by the black box task, only while it is idle on the ground
bool wifi_cli_busy(void);  // true while a firmware update is coming in: takeoff waits

#endif
