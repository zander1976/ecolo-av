import os, subprocess, sys, shutil
print('ps is', shutil.which('ps'), 'COLUMNS', os.environ.get('COLUMNS'), 'LD', os.environ.get('LD_LIBRARY_PATH'))
c = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(9)  # record'])
for opts in ([], ['-ww']):
    s = subprocess.run(['ps', *opts, '-o', 'command=', '-p', str(c.pid)], capture_output=True, text=True)
    print('DIAG', opts, s.returncode, repr(s.stdout), repr(s.stderr[:300]))
c.kill()
