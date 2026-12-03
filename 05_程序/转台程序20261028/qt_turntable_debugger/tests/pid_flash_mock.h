#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void PIDFlashMock_Reset(void);
extern int pid_mock_fail_word,pid_mock_fail_erase,pid_mock_bad_read_mask,pid_mock_layout_valid;
extern int pid_mock_fail_next_program,pid_mock_bad_read_word[2];
extern unsigned pid_mock_erases,pid_mock_programs;
uint32_t *PIDFlashMock_Record(unsigned slot);
#ifdef __cplusplus
}
#endif
