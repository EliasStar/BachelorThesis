set print pretty on
set print elements 0
set print object on
set print max-depth 10
set auto-load safe-path /

python
import os, sys, glob
roots = [
    os.getenv('IDF_TOOLS_PATH') or os.path.expanduser('~/.espressif'),
    '/opt', '/usr/local'
]
cands = []
for root in roots:
    if not root: continue
    cands += glob.glob(os.path.join(root, '**', 'share', 'gcc-*', 'python'), recursive=True)

for p in cands:
    if os.path.exists(os.path.join(p, 'libstdcxx', 'v6', 'printers.py')):
        sys.path.insert(0, p)
        from libstdcxx.v6.printers import register_libstdcxx_printers
        register_libstdcxx_printers(gdb)
        break
end
