"""Fails if the EXE imports a Windows function that Windows XP does not have."""
import sys, pefile
# Functions seen in mingw runtimes or easily used by accident that need Vista or later.
VISTA = {'InitializeConditionVariable','SleepConditionVariableCS','SleepConditionVariableSRW','WakeConditionVariable',
 'WakeAllConditionVariable','InitializeSRWLock','AcquireSRWLockExclusive','ReleaseSRWLockExclusive','GetThreadId',
 'GetTickCount64','InitOnceExecuteOnce','InitializeCriticalSectionEx','CreateEventExW','GetFinalPathNameByHandleW',
 'GetSystemTimePreciseAsFileTime','SetThreadDescription','CompareStringEx','LCMapStringEx','CreateSymbolicLinkW',
 'GetLocaleInfoEx','TryAcquireSRWLockExclusive','K32GetProcessMemoryInfo','CancelIoEx','GetProcessIdOfThread'}
p = pefile.PE(sys.argv[1])
names = {i.name.decode() for d in p.DIRECTORY_ENTRY_IMPORT for i in d.imports if i.name}
dlls = {d.dll.decode().lower() for d in p.DIRECTORY_ENTRY_IMPORT}
bad = names & VISTA
crt = {d for d in dlls if d.startswith('api-ms') or d.startswith('ucrt') or d.startswith('vcruntime') or 'gcc' in d or 'stdc' in d}
ver = (p.OPTIONAL_HEADER.MajorSubsystemVersion, p.OPTIONAL_HEADER.MinorSubsystemVersion)
print('DLLs:', ', '.join(sorted(dlls)))
print('not on XP:', sorted(bad) or 'none', '| extra runtimes:', sorted(crt) or 'none', '| subsystem', ver)
sys.exit(1 if bad or crt or ver > (5, 1) else 0)
