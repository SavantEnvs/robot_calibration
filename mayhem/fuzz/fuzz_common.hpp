// Shared helper: stage the fuzz input as a scratch file in $TMPDIR (the APIs under test take a path).
#pragma once
#include <cstdint>
#include <cstdlib>
#include <string>
#include <unistd.h>

namespace fuzz
{
// Writes data to a fresh mkstemp() file; returns its path ("" on failure). Caller unlinks it.
inline std::string write_temp(const uint8_t* data, size_t size, const char* suffix)
{
  const char* dir = getenv("TMPDIR");
  std::string path = std::string(dir && *dir ? dir : "/tmp") + "/rcfuzz-XXXXXX" + suffix;
  int fd = mkstemps(&path[0], static_cast<int>(std::string(suffix).size()));
  if (fd < 0)
    return "";
  size_t off = 0;
  while (off < size)
  {
    ssize_t n = write(fd, data + off, size - off);
    if (n <= 0)
      break;
    off += static_cast<size_t>(n);
  }
  close(fd);
  return path;
}
}  // namespace fuzz
