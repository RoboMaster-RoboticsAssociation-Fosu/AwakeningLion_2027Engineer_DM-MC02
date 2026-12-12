"""Build the production FIFO on Linux with POSIX mutexes at its RTOS boundary."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
with tempfile.TemporaryDirectory() as folder:
    build = Path(folder)
    (build/'stm32h7xx.h').write_text('#include <stdint.h>\n#include <stdlib.h>\n'
                                    '#define __set_PRIMASK(value) abort()\n')
    for header in ('FreeRTOSConfig.h', 'FreeRTOS.h', 'queue.h'):
        (build/header).write_text('')
    (build/'semphr.h').write_text("""#include <pthread.h>
#include <assert.h>
typedef pthread_mutex_t *SemaphoreHandle_t;
#define xSemaphoreTake(mutex, timeout) assert(pthread_mutex_lock(mutex) == 0)
#define xSemaphoreGive(mutex) assert(pthread_mutex_unlock(mutex) == 0)
""")
    compilers = ([os.environ['CC']] if os.environ.get('CC') else
                 [cc for cc in ('gcc', 'clang') if shutil.which(cc)])
    if not compilers:
        raise RuntimeError('A POSIX C compiler is required (set CC or install gcc/clang).')
    for cc in compilers:
        binary = build/'fifo_test'
        subprocess.run([cc, '-std=c99', '-D_XOPEN_SOURCE=700', '-pthread', '-Wall', '-Wextra',
                        '-Werror', '-I', build, '-I', HERE.parent, HERE.parent/'FIFO.c',
                        HERE/'test_fifo.c', '-o', binary], check=True)
        subprocess.run([binary], check=True, timeout=10)
        print(f'{cc}: nonrecursive mutex, empty/full, wrap, 255/256 and 65535/65536 passed')
