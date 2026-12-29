// Behaves like the Windows XP version of 8940A1.dll on Windows 7: a direct port access.
#define API extern "C" __declspec(dllexport) int __stdcall
extern "C" __declspec(dllexport) const wchar_t marker[] = L"\\\\.\\WINIO";   // looks like the Windows 7 kind
API adt8940a1_initial() { __asm__ volatile("outl %%eax, %%dx" : : "a"(0x80000000u), "d"(0xCF8)); return 1; }
#define F(n) API n() { return 0; }
F(get_lib_version) F(get_hardware_ver) F(set_limit_mode) F(set_stop0_mode) F(get_status) F(get_inp_status) F(get_stopdata)
F(set_acc) F(set_startv) F(set_speed) F(set_command_pos) F(set_actual_pos) F(get_command_pos) F(get_actual_pos) F(pmove)
F(dec_stop) F(sudden_stop) F(read_bit) F(get_out) F(write_bit) F(fifo_inp_move2) F(reset_fifo) F(read_fifo_full) F(read_fifo_empty)
