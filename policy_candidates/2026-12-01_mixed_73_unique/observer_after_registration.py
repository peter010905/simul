"""Run the passive strict observer with a post-registration pose timestamp gate."""
import inspect
from pathlib import Path
import runpy
import sys

from replay_witness_clock import callbacks


def main(observer):
    namespace = runpy.run_path(str(observer))
    trial = namespace['m'].PassiveExamTrial
    base = next(cls for cls in trial.__mro__ if cls.__name__ == 'Trial')
    original = base.truth
    source = inspect.getsourcefile(original)
    _, corrected = callbacks(source, stamp_to_seconds=original.__globals__['seconds'])
    base.truth = corrected
    namespace['m'].main(trial, observer.with_name('portable.launch.py'))


if __name__ == '__main__':
    main(Path(sys.argv[1]).resolve())
