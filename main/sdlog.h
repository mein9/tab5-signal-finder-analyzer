// Logs what the scanner hears to a CSV file on the SD card.
//
// Only call these from the UI task.
#pragma once

#include <stdint.h>

// Initializes the SD logger lock. Call once before using SD functions.
void        sdlog_init();

// Mounts the SD card if it isn't already. False if there is no usable card.
bool        sdlog_mount_card();
// Unmounts the SD card so a reinserted card can be mounted cleanly.
void        sdlog_unmount_card();

bool        sdlog_active();
bool        sdlog_start();        // mounts the card and opens a new file
void        sdlog_stop();
void        sdlog_tick();         // call often; writes a batch every 10 s
uint32_t    sdlog_rows();
const char *sdlog_status();       // one line for the screen
