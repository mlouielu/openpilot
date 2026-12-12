import os

from openpilot.common.hardware.hw import Paths
from openpilot.common.swaglog import cloudlog
from openpilot.system.loggerd.deleter import PRESERVE_ATTR_NAME, PRESERVE_ATTR_VALUE
from openpilot.system.loggerd.uploader import listdir_by_creation
from openpilot.system.loggerd.xattr_cache import setxattr


def preserve_current_segment() -> str | None:
  """Keep the deleter off the newest segment and the two before it, as a bookmark does.
  For daemons: only one process may publish userBookmark, and the UI does"""
  try:
    segments = [d for d in listdir_by_creation(Paths.log_root()) if "--" in d]
    if not segments:
      return None
    path = os.path.join(Paths.log_root(), segments[-1])
    setxattr(path, PRESERVE_ATTR_NAME, PRESERVE_ATTR_VALUE)
    return segments[-1]
  except OSError:
    cloudlog.exception("preserving the current segment failed")
    return None
