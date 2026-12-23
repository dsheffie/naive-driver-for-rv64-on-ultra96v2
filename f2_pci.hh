#ifndef __F2_PCI_HH__
#define __F2_PCI_HH__
/* AWS F2 host side: henry's control registers are the CL's OCL window (app PF BAR0)
 * and henry's DRAM is the card DDR behind PCIS (app PF BAR4) at offset 0 -- the
 * driver writes DDR base 0 into reg 6, so a guest PA maps to the same offset the
 * Zynq build uses from its reserved-memory base.  Both are mapped through sysfs
 * (no AWS SDK needed); BAR4 is mapped write-combining (resource4_wc), so ring_wmb()
 * (a full fence on x86) must precede every doorbell. */
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <dirent.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

/* the CL's PCIe ids (cl_id_defines.vh CL_SH_ID0) */
static const uint32_t F2_VENDOR = 0x1d0f;
static const uint32_t F2_DEVICE = 0xf010;

static inline uint32_t f2_read_hex(const std::string &path) {
  FILE *f = fopen(path.c_str(), "r");
  if(f == nullptr) {
    return 0;
  }
  unsigned v = 0;
  if(fscanf(f, "%x", &v) != 1) {
    v = 0;
  }
  fclose(f);
  return v;
}

/* the app PF of the first loaded henry CL, or $F2_BDF (e.g. 0000:34:00.0) */
static inline std::string f2_find_bdf() {
  const char *env = getenv("F2_BDF");
  if(env != nullptr) {
    return env;
  }
  std::string found;
  DIR *d = opendir("/sys/bus/pci/devices");
  if(d == nullptr) {
    return found;
  }
  struct dirent *e;
  while((e = readdir(d)) != nullptr) {
    if(e->d_name[0] == '.') {
      continue;
    }
    std::string dev = std::string("/sys/bus/pci/devices/") + e->d_name;
    if((f2_read_hex(dev + "/vendor") == F2_VENDOR) && (f2_read_hex(dev + "/device") == F2_DEVICE)) {
      if(found.empty() or (std::string(e->d_name) < found)) {
        found = e->d_name;
      }
    }
  }
  closedir(d);
  return found;
}

/* map len bytes of a BAR's sysfs resource file (resource0, resource4_wc, ...) */
static inline void *f2_map(const std::string &bdf, const char *res, size_t len) {
  std::string path = "/sys/bus/pci/devices/" + bdf + "/" + res;
  int fd = open(path.c_str(), O_RDWR | O_SYNC);
  if(fd < 0) {
    perror(path.c_str());
    return nullptr;
  }
  void *p = mmap(nullptr, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  close(fd);
  if(p == MAP_FAILED) {
    perror(("mmap " + path).c_str());
    return nullptr;
  }
  return p;
}

#endif
