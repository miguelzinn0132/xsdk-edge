// Why xbdm's and Aurora's screenshots of an xsdk title come out as a 1280x720 frame read as 640x480: the kernel's
// display information still names the 640x480 front buffer it opened with (docs/HARDWARE.md, "VdSwap writes only a
// fence"), and the screenshot reads the front buffer by it. probe_screenshot.txt beside the .xex picks the mode:
// - look, the default: logs VdGetCurrentDisplayInformation before and while presenting, and the first instructions of
//   the kernel's VdGetCurrentDisplayInformation, to find where it keeps them; presents a bar scene for 60 s, for the
//   user to take a screenshot;
// - patch: the same, but first finds the kernel's copy of the display information and writes the front buffer's
//   size into it, logging each step, puts it back at the end.

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bar_scene.h"
#include "xsdk/gpu.h"
#include "xsdk/kernel.h"
#include "xsdk/log.h"
#include "xsdk/present.h"

enum {
	ORDINAL_DISPLAY_INFORMATION = 0x1BA,
	CODE_WORDS = 48,
	// How far around each address the code builds the search for the display information goes.
	SEARCH_BYTES = 0x400,
	SHOW_FRAMES = 60 * 60,
	BEGIN_TIMEOUT_MS = 1000,
	MODE_BYTES = 32,
};

static void log_information(const char *when)
{
	DISPLAY_INFO info;
	memset(&info, 0, sizeof info);
	VdGetCurrentDisplayInformation(&info);
	xsdk_log_write("%s: front buffer %ux%u, formats %u %u, display %ux%u, actual width %u", when,
		(unsigned)info.front_buffer_width, (unsigned)info.front_buffer_height,
		(unsigned)info.front_buffer_color_format, (unsigned)info.front_buffer_pixel_format,
		(unsigned)info.display_width, (unsigned)info.display_height, (unsigned)info.actual_display_width);
}

static const uint32_t *export_code(void)
{
	HANDLE kernel = 0;
	void *address = NULL;
	if (XexGetModuleHandle("xboxkrnl.exe", &kernel) != 0 ||
		XexGetProcedureAddress(kernel, ORDINAL_DISPLAY_INFORMATION, &address) < 0)
		return NULL;
	return address;
}

// The addresses the code builds with lis then addi or a load or store off the same register: candidates for where the
// kernel keeps the display information.
static uint32_t candidates(const uint32_t *code, uint32_t *found, uint32_t room)
{
	uint32_t count = 0;
	uint32_t high[32] = {0};
	bool has_high[32] = {false};
	for (uint32_t i = 0; i < CODE_WORDS && count < room; i++) {
		const uint32_t word = code[i];
		const uint32_t opcode = word >> 26;
		const uint32_t rt = (word >> 21) & 31;
		const uint32_t ra = (word >> 16) & 31;
		const int32_t immediate = (int16_t)(word & 0xFFFF);
		if (opcode == 15 && ra == 0) { // lis
			high[rt] = (word & 0xFFFF) << 16;
			has_high[rt] = true;
		} else if (has_high[ra] && (opcode == 14 || (opcode >= 32 && opcode <= 45))) { // addi, lwz..sthu
			found[count++] = high[ra] + immediate;
		}
	}
	return count;
}

// Finds the front buffer's width and height, as VdGetCurrentDisplayInformation gives them, as two halfwords near a
// candidate, followed by the same scaler parameters: the kernel's copy.
static volatile uint16_t *find_copy(const uint32_t *code)
{
	DISPLAY_INFO info;
	memset(&info, 0, sizeof info);
	VdGetCurrentDisplayInformation(&info);
	uint32_t found[16];
	const uint32_t count = candidates(code, found, 16);
	for (uint32_t c = 0; c < count; c++) {
		xsdk_log_write("candidate %u: %08X, protection %08X", (unsigned)c, (unsigned)found[c],
			(unsigned)MmQueryAddressProtect(found[c] & ~0xFFFu));
		if (!MmIsAddressValid((const void *)found[c]))
			continue;
		const uint8_t *lo = (const uint8_t *)(found[c] - SEARCH_BYTES);
		for (const uint8_t *at = lo; at < lo + 2 * SEARCH_BYTES; at += 2) {
			if (!MmIsAddressValid(at) || !MmIsAddressValid(at + sizeof info))
				continue;
			if (memcmp(at, &info, 4) == 0 && memcmp(at + 8, info.scaler_parameters, sizeof info.scaler_parameters) == 0) {
				xsdk_log_write("the kernel's copy at %08X", (unsigned)(uintptr_t)at);
				return (volatile uint16_t *)at;
			}
		}
	}
	return NULL;
}

static void read_mode(char *mode)
{
	strcpy(mode, "look");
	FILE *file = fopen("probe_screenshot.txt", "r");
	if (!file)
		return;
	char line[MODE_BYTES] = "";
	if (fgets(line, sizeof line, file))
		line[strcspn(line, "\r\n ")] = '\0';
	fclose(file);
	if (line[0])
		strcpy(mode, line);
}

int main(void)
{
	char mode[MODE_BYTES];
	read_mode(mode);
	xsdk_log_write("probe_screenshot: mode %s", mode);
	log_information("at the start");
	const uint32_t *code = export_code();
	if (code)
		for (uint32_t i = 0; i < CODE_WORDS; i += 8)
			xsdk_log_write("VdGetCurrentDisplayInformation+%02X: %08X %08X %08X %08X %08X %08X %08X %08X",
				(unsigned)(i * 4), (unsigned)code[i], (unsigned)code[i + 1], (unsigned)code[i + 2],
				(unsigned)code[i + 3], (unsigned)code[i + 4], (unsigned)code[i + 5], (unsigned)code[i + 6],
				(unsigned)code[i + 7]);

	BarScene scene;
	uint32_t width = 0, height = 0;
	if (!NT_SUCCESS(xsdk_gpu_open()) || !bar_scene_open(&scene, 0xFFFFFFFF) ||
		!NT_SUCCESS(xsdk_present_open(XSDK_DISPLAY_720P, 2, 1, &width, &height))) {
		xsdk_log_write("probe_screenshot: the display didn't open");
		return 0;
	}
	volatile uint16_t *copy = NULL;
	uint16_t old[2] = {0};
	for (uint32_t frame = 0; frame < SHOW_FRAMES; frame++) {
		uint32_t address = 0;
		if (!NT_SUCCESS(xsdk_present_begin(&address, BEGIN_TIMEOUT_MS)))
			break;
		bar_scene_draw(&scene, frame, address);
		xsdk_present_end();
		if (frame == 30) {
			log_information("presenting");
			if (strcmp(mode, "patch") == 0 && code && (copy = find_copy(code))) {
				old[0] = copy[0];
				old[1] = copy[1];
				xsdk_log_write("writing %ux%u over %ux%u", (unsigned)width, (unsigned)height, (unsigned)old[0],
					(unsigned)old[1]);
				copy[0] = (uint16_t)width;
				copy[1] = (uint16_t)height;
				log_information("after the write");
			}
			xsdk_log_write("probe_screenshot: take the screenshot now; 60 s");
		}
	}
	if (copy) {
		copy[0] = old[0];
		copy[1] = old[1];
		log_information("put back");
	}
	xsdk_present_close();
	bar_scene_close(&scene);
	xsdk_log_write("probe_screenshot: done");
	return 0;
}
