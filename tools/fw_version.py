"""PlatformIO pre-build script for the PCB builds: writes include/fw_version.h (not in git) with
the version this firmware is built from, so the boot log and the web page say what is running.

  METH_FW_VERSION  "1.2.1" on its release tag (v1.2.1), "1.2.1+" for anything after it
  METH_FW_COMMIT   the first 8 hex digits of the git commit, "+changes" when built with
                   uncommitted edits
  METH_FW_BUILD    the commit as a number, unless the build already sets it (CI does)

The header is rewritten only when it changes, so an unchanged tree does not rebuild.
"""
import pathlib
import subprocess

Import('env')  # noqa: F821 (PlatformIO)

root = pathlib.Path(env.subst('$PROJECT_DIR'))  # noqa: F821


def git(*args):
    try:
        return subprocess.run(['git', *args], cwd=root, capture_output=True, text=True, timeout=10).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ''


version = ''.join(c for c in (root / 'VERSION').read_text() if c in '0123456789.') or '0'
commit = git('rev-parse', 'HEAD')[:8]
tags = git('tag', '--points-at', 'HEAD').split()
changed = bool(git('status', '--porcelain', '--untracked-files=no'))
full = version if f'v{version}' in tags and not changed else version + '+'
shown = (commit or 'unknown') + ('+changes' if changed else '')
text = f'''// Written by tools/fw_version.py at build time: not in git.
#pragma once
#define METH_FW_VERSION "{full}"
#define METH_FW_COMMIT "{shown}"
#ifndef METH_FW_BUILD
#define METH_FW_BUILD 0x{commit or '0'}UL
#endif
'''
out = root / 'include' / 'fw_version.h'
if not out.exists() or out.read_text() != text:
    out.write_text(text, newline='\n')
print(f'fw_version: {full} ({shown})')
