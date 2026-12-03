/*
 * falcon_lpt: the HPS side of the core's printer port (rtl/falcon/falcon_lpt.sv).
 *
 * The core puts every byte the machine strobes out of its Centronics port in a ring
 * in DDR3 at 0x30EB8000 (guest $EB8000); 16-bit words in guest (big endian) byte order:
 *   +$0000 MAGIC $4C50 ("LP", written here)   +$0002 HEARTBEAT (here, ten a second)
 *   +$0004 HEAD (core): bytes put in, a free-running count
 *   +$0006 TAIL (here): bytes taken out
 *   +$0008 STATUS (here): bit 0 = the printer cannot take data now (the core's BUSY)
 *   +$0800 + 2*n ring entry n (0..2047), the byte in the low half
 * While this program runs the machine sees a printer; without it, one switched off.
 *
 * The bytes go, unchanged, to the first of these that is there:
 *   - a USB printer or USB-to-parallel cable (USB class 7), driven through usbfs: the
 *     MiSTer kernel has no usblp.  Its status byte (paper out, off line, error) holds
 *     the core's BUSY high;
 *   - -i ipp://ADDRESS[:PORT]/printers/NAME: a CUPS queue (IPP Print-Job), a job at a
 *     time once it has ended.  CUPS is left to tell what the job is (PostScript, PDF,
 *     text: it prints those on any printer); what it does not know (ESC/P, PCL) is sent
 *     again as raw data, for a printer that speaks what the machine's driver wrote;
 *   - -n ADDRESS[:PORT]: a network printer's raw port (9100) at an IPv4 address, one
 *     connection a job;
 *   - a file a job in DIR (-o, default /media/fat/printer): print-YYYYMMDD-HHMMSS.prn.
 * A job ends after -t SECONDS (default 5) without a byte.
 *
 *   falcon_lpt [-o DIR] [-i ipp://...] [-n ADDRESS[:PORT]] [-t SECONDS] [-U] [-c CPU] [-k] [-v]
 *     -u USER      the name on a CUPS job (default atari)
 *     -U           do not look for a USB printer
 *     -k           keep a copy in DIR of what a USB printer was sent
 *   falcon_lpt -f FILE              send FILE to the USB printer and stop (testing a cable)
 *   falcon_lpt -m FILE ...          map FILE instead of /dev/mem (testing)
 */
#define _GNU_SOURCE
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <linux/usbdevice_fs.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>

#define LPT_PHYS   0x30EB8000u
#define LPT_SIZE   0x2000u
#define MAGIC      0x4C50
#define HEARTBEAT  0x02
#define HEAD       0x04
#define TAIL       0x06
#define STATUS     0x08
#define RING       0x800u
#define RING_N     2048u

static volatile uint8_t *mb;
static int verbose;
static volatile sig_atomic_t quit;

/* A word the core may be writing: one 16-bit load, taken twice until both agree.  Read a byte
   at a time, HEAD going $01FF -> $0200 could be seen as $0100, which looked like a ring that
   was not ours and threw away what was waiting in it. */
static unsigned rd16(unsigned o)
{
	for (;;) {
		uint16_t a = *(volatile uint16_t *)(mb + o), b = *(volatile uint16_t *)(mb + o);
		if (a == b) return (a & 0xff) << 8 | a >> 8;
	}
}
static void wr16(unsigned o, unsigned v) { *(volatile uint16_t *)(mb + o) = (v & 0xff) << 8 | (v >> 8 & 0xff); }  /* one store: the core reads it as a word */
static void on_signal(int s) { (void)s; quit = 1; }

static double now(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec + t.tv_nsec / 1e9;
}

/* ---- the sinks: each takes up to n bytes and returns how many went (0: not now) ---- */

/* a file a job */
static const char *outdir = "/media/fat/printer";
static int file_fd = -1;

static int file_put(const uint8_t *p, int n)
{
	if (file_fd < 0) {
		char name[512], stamp[32];
		time_t t = time(NULL);
		strftime(stamp, sizeof stamp, "%Y%m%d-%H%M%S", localtime(&t));
		mkdir(outdir, 0777);
		for (int k = 0; file_fd < 0 && k < 100; k++) {
			if (k) snprintf(name, sizeof name, "%s/print-%s-%d.prn", outdir, stamp, k);
			else snprintf(name, sizeof name, "%s/print-%s.prn", outdir, stamp);
			file_fd = open(name, O_WRONLY | O_CREAT | O_EXCL, 0666);
			if (file_fd < 0 && errno != EEXIST) break;
		}
		if (file_fd < 0) { if (verbose) perror("falcon_lpt: output file"); return 0; }
		if (verbose) fprintf(stderr, "falcon_lpt: job to %s\n", name);
	}
	int w = write(file_fd, p, n);
	return w > 0 ? w : 0;
}

static void file_end(void)
{
	if (file_fd >= 0) { fsync(file_fd); close(file_fd); file_fd = -1; }
}

/* a network printer's raw port */
static char net_host[256], net_port[16] = "9100";
static int net_fd = -1;
static double net_retry;

static int net_put(const uint8_t *p, int n)
{
	if (net_fd < 0) {
		if (now() < net_retry) return 0;
		net_retry = now() + 2;
		struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(atoi(net_port)) };
		if (inet_pton(AF_INET, net_host, &sa.sin_addr) != 1) return 0;
		int s = socket(AF_INET, SOCK_STREAM, 0);
		if (s < 0) return 0;
		struct timeval tv = { 2, 0 };
		setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
		if (connect(s, (struct sockaddr *)&sa, sizeof sa) == 0) net_fd = s;
		else close(s);
		if (net_fd < 0) return 0;
		if (verbose) fprintf(stderr, "falcon_lpt: job to %s:%s\n", net_host, net_port);
	}
	int w = send(net_fd, p, n, MSG_NOSIGNAL);
	if (w < 0 && errno != EAGAIN && errno != EWOULDBLOCK) { close(net_fd); net_fd = -1; }
	return w > 0 ? w : 0;
}

static void net_end(void)
{
	if (net_fd >= 0) { shutdown(net_fd, SHUT_WR); close(net_fd); net_fd = -1; }
}

/* a CUPS queue: the job is kept until it ends, then sent as one IPP Print-Job (RFC 8011) by a
   child, so that the ring is served meanwhile */
static const char *ipp_uri, *ipp_user = "atari";
static uint8_t *ipp_job;
static size_t ipp_n, ipp_cap;

static int ipp_put(const uint8_t *p, int n)
{
	if (ipp_n + n > ipp_cap) {
		size_t cap = (ipp_n + n) * 2 + 65536;
		uint8_t *q = realloc(ipp_job, cap);
		if (!q) return 0;                               /* no memory: the machine waits */
		ipp_job = q; ipp_cap = cap;
	}
	memcpy(ipp_job + ipp_n, p, n);
	ipp_n += n;
	return n;
}

static uint8_t *ipp_attr(uint8_t *b, int tag, const char *name, const char *val)
{
	size_t nl = strlen(name), vl = strlen(val);
	*b++ = tag; *b++ = nl >> 8; *b++ = nl; memcpy(b, name, nl); b += nl;
	*b++ = vl >> 8; *b++ = vl; memcpy(b, val, vl);
	return b + vl;
}
static int send_all(int fd, const uint8_t *p, size_t n)
{
	while (n) {
		ssize_t w = send(fd, p, n, MSG_NOSIGNAL);
		if (w < 0) { if (errno == EINTR) continue; return -1; }
		p += w; n -= w;
	}
	return 0;
}
/* one Print-Job; the IPP status, or -1 when there was no answer to read */
static int ipp_send(const char *format)
{
	char host[256], path[512] = "/", name[64];
	static uint8_t r[2048], a[4096];
	const char *p = strstr(ipp_uri, "://");
	if (!p || strlen(ipp_uri) > 500) { fprintf(stderr, "falcon_lpt: %s is not an ipp:// address\n", ipp_uri); return -1; }
	p += 3;
	const char *sl = strchr(p, '/');
	snprintf(host, sizeof host, "%.*s", (int)(sl ? sl - p : (long)strlen(p)), p);
	if (sl) snprintf(path, sizeof path, "%s", sl);
	int port = 631;
	char *c = strrchr(host, ':');
	if (c) { *c = 0; port = atoi(c + 1); }
	struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(port) };
	if (inet_pton(AF_INET, host, &sa.sin_addr) != 1) { fprintf(stderr, "falcon_lpt: %s is not an IPv4 address\n", host); return -1; }

	static const uint8_t head[] = { 1, 1, 0x00, 0x02, 0, 0, 0, 1, 0x01 };   /* IPP 1.1, Print-Job, request 1, operation attributes */
	time_t t = time(NULL);
	strftime(name, sizeof name, "Atari print %Y-%m-%d %H:%M:%S", localtime(&t));
	uint8_t *b = r;
	memcpy(b, head, sizeof head); b += sizeof head;
	b = ipp_attr(b, 0x47, "attributes-charset", "utf-8");
	b = ipp_attr(b, 0x48, "attributes-natural-language", "en");
	b = ipp_attr(b, 0x45, "printer-uri", ipp_uri);
	b = ipp_attr(b, 0x42, "requesting-user-name", ipp_user);
	b = ipp_attr(b, 0x42, "job-name", name);
	b = ipp_attr(b, 0x49, "document-format", format);
	*b++ = 0x03;
	char h[1024];
	int hn = snprintf(h, sizeof h, "POST %s HTTP/1.1\r\nHost: %s:%d\r\nContent-Type: application/ipp\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n",
	                  path, host, port, (size_t)(b - r) + ipp_n);

	int fd = socket(AF_INET, SOCK_STREAM, 0), st = -1;
	if (fd < 0 || connect(fd, (struct sockaddr *)&sa, sizeof sa)) { fprintf(stderr, "falcon_lpt: %s: %s\n", ipp_uri, strerror(errno)); if (fd >= 0) close(fd); return -1; }
	if (send_all(fd, (uint8_t *)h, hn) || send_all(fd, r, b - r) || send_all(fd, ipp_job, ipp_n))
		fprintf(stderr, "falcon_lpt: %s: %s\n", ipp_uri, strerror(errno));
	else {
		/* the answer: an HTTP status, and after the blank line the IPP status in bytes 2-3 */
		size_t n = 0;
		ssize_t k;
		while (n < sizeof a - 1 && (k = read(fd, a + n, sizeof a - 1 - n)) > 0) n += k;
		a[n] = 0;
		char *body = strstr((char *)a, "\r\n\r\n");
		int http = n > 12 ? atoi((char *)a + 9) : 0;
		if (http == 100 && body) {                      /* 100 Continue, then the real answer */
			char *nx = strstr(body + 4, "HTTP/");
			if (nx) { http = atoi(nx + 9); body = strstr(nx, "\r\n\r\n"); }
		}
		if (http != 200 || !body || (size_t)(body + 8 - (char *)a) > n)
			fprintf(stderr, "falcon_lpt: %s: HTTP answer %d\n", ipp_uri, http);
		else st = (uint8_t)body[6] << 8 | (uint8_t)body[7];
	}
	close(fd);
	return st;
}

static void ipp_end(void)
{
	if (!ipp_n) return;
	pid_t pid = fork();
	if (pid < 0) perror("falcon_lpt: fork");
	if (pid == 0) {
		const char *fmt = "application/octet-stream";       /* CUPS works out what it is */
		int st = ipp_send(fmt);
		if (st == 0x040a) st = ipp_send(fmt = "application/vnd.cups-raw");   /* document-format-not-supported: as it is */
		if (st >= 0x0100) fprintf(stderr, "falcon_lpt: %s: IPP status %04x\n", ipp_uri, st);
		else if (st >= 0 && verbose) fprintf(stderr, "falcon_lpt: %zu bytes sent to %s as %s\n", ipp_n, ipp_uri, fmt);
		_exit(st < 0 || st >= 0x0100);
	}
	ipp_n = 0;
}

/* a USB printer-class device through usbfs */
static int usb_fd = -1, usb_if, usb_ep;
static double usb_scan;

static int sysfs_hex(const char *dir, const char *name)
{
	char path[600], buf[32];
	snprintf(path, sizeof path, "%s/%s", dir, name);
	int fd = open(path, O_RDONLY);
	if (fd < 0) return -1;
	int n = read(fd, buf, sizeof buf - 1);
	close(fd);
	if (n <= 0) return -1;
	buf[n] = 0;
	return strtol(buf, NULL, 16);
}

static int sysfs_dec(const char *dir, const char *name)
{
	char path[600], buf[32];
	snprintf(path, sizeof path, "%s/%s", dir, name);
	int fd = open(path, O_RDONLY);
	if (fd < 0) return -1;
	int n = read(fd, buf, sizeof buf - 1);
	close(fd);
	if (n <= 0) return -1;
	buf[n] = 0;
	return atoi(buf);
}

/* the first interface of class 7 with a bulk OUT endpoint */
static void usb_find(void)
{
	static const char *root = "/sys/bus/usb/devices";
	DIR *d = opendir(root);
	if (!d) return;
	struct dirent *e;
	while (usb_fd < 0 && (e = readdir(d))) {
		char *colon = strchr(e->d_name, ':');
		if (!colon) continue;                               /* interfaces are BUS-PORT:CFG.IF */
		char idir[400], ddir[400];
		snprintf(idir, sizeof idir, "%s/%s", root, e->d_name);
		if (sysfs_hex(idir, "bInterfaceClass") != 7) continue;
		int ep = -1;
		DIR *id = opendir(idir);
		struct dirent *ie;
		while (id && (ie = readdir(id))) {
			if (strncmp(ie->d_name, "ep_", 3)) continue;
			char edir[700];
			snprintf(edir, sizeof edir, "%s/%s", idir, ie->d_name);
			int addr = sysfs_hex(edir, "bEndpointAddress"), attr = sysfs_hex(edir, "bmAttributes");
			if (addr >= 0 && !(addr & 0x80) && (attr & 3) == 2) ep = addr;
		}
		if (id) closedir(id);
		if (ep < 0) continue;
		snprintf(ddir, sizeof ddir, "%s/%.*s", root, (int)(colon - e->d_name), e->d_name);
		int bus = sysfs_dec(ddir, "busnum"), dev = sysfs_dec(ddir, "devnum");
		int ifn = sysfs_hex(idir, "bInterfaceNumber");
		if (bus < 0 || dev < 0 || ifn < 0) continue;
		char node[64];
		snprintf(node, sizeof node, "/dev/bus/usb/%03d/%03d", bus, dev);
		int fd = open(node, O_RDWR);
		if (fd < 0) continue;
		struct usbdevfs_ioctl disc = { .ifno = ifn, .ioctl_code = USBDEVFS_DISCONNECT };
		ioctl(fd, USBDEVFS_IOCTL, &disc);                    /* a kernel driver, if one has it */
		if (ioctl(fd, USBDEVFS_CLAIMINTERFACE, &ifn) < 0) { close(fd); continue; }
		/* SET_INTERFACE, as usblp does: a PL2305 cable stalls its bulk endpoint until it has had one.
		   Alternate setting 0 is the one-way protocol; on the two-way one that cable's writes time out. */
		struct usbdevfs_setinterface si = { .interface = ifn, .altsetting = 0 };
		ioctl(fd, USBDEVFS_SETINTERFACE, &si);
		usb_fd = fd; usb_if = ifn; usb_ep = ep;
		if (verbose) fprintf(stderr, "falcon_lpt: USB printer %s interface %d endpoint %02x\n", node, ifn, ep);
	}
	closedir(d);
}

static int usb_out;                                     /* a transfer is with the printer */
static void usb_drop(void)
{
	usb_out = 0;
	if (usb_fd >= 0) { close(usb_fd); usb_fd = -1; if (verbose) fprintf(stderr, "falcon_lpt: USB printer gone\n"); }
}

/* GET_PORT_STATUS: bit 5 paper empty, bit 4 selected, bit 3 no error.  A device that
   does not answer is taken as ready. */
static int usb_status = 0x18;
static int usb_ready(void)
{
	uint8_t st = 0x18;
	struct usbdevfs_ctrltransfer c = { .bRequestType = 0xA1, .bRequest = 1, .wValue = 0,
		.wIndex = usb_if, .wLength = 1, .timeout = 500, .data = &st };
	if (ioctl(usb_fd, USBDEVFS_CONTROL, &c) < 0) {
		if (errno == ENODEV) { usb_drop(); return 0; }
		return 1;
	}
	usb_status = st;
	return (st & 0x38) == 0x18;
}

/* Up to 256 bytes to the printer, and how many it took.  A printer takes bytes at the
   speed it prints once its buffer is full, so a transfer can stay out for seconds: it is
   left out (the heartbeat must go on) and 0 is returned until it completes.  It is never
   cancelled: a cancelled transfer's count cannot be trusted (seen with dwc2 and a
   PL2305: bytes missing on paper), and neither can USBDEVFS_BULK's after a timeout. */
static struct usbdevfs_urb usb_urb;
static uint8_t usb_buf[256];
static int usb_put(const uint8_t *p, int n)
{
	struct usbdevfs_urb *r = NULL;
	if (!usb_out) {
		memset(&usb_urb, 0, sizeof usb_urb);
		usb_urb.type = USBDEVFS_URB_TYPE_BULK;
		usb_urb.endpoint = usb_ep;
		usb_urb.buffer = usb_buf;
		usb_urb.buffer_length = n > (int)sizeof usb_buf ? (int)sizeof usb_buf : n;
		memcpy(usb_buf, p, usb_urb.buffer_length);
		if (ioctl(usb_fd, USBDEVFS_SUBMITURB, &usb_urb) < 0) {
			if (errno == ENODEV || errno == ESHUTDOWN) usb_drop();
			else if (verbose > 1) perror("falcon_lpt: USB submit");
			return 0;
		}
		usb_out = 1;
	}
	for (int ms = 0; ; ms += 2) {
		if (ioctl(usb_fd, USBDEVFS_REAPURBNDELAY, &r) == 0) break;
		if (errno == ENODEV) { usb_out = 0; usb_drop(); return 0; }
		if (ms >= 50) return 0;
		usleep(2000);
	}
	usb_out = 0;
	if (usb_urb.status == -EPIPE) {                         /* a stalled endpoint: clear it and try again later */
		unsigned ep = usb_ep;
		ioctl(usb_fd, USBDEVFS_CLEAR_HALT, &ep);
		if (verbose) fprintf(stderr, "falcon_lpt: the USB endpoint stalled\n");
	}
	return usb_urb.actual_length;
}

int main(int argc, char **argv)
{
	const char *memfile = NULL;
	int c, cpu = -1, use_usb = 1, keep = 0, was_ready = 1;
	const char *sendfile = NULL;
	double idle = 5;

	while ((c = getopt(argc, argv, "o:i:u:n:t:Uc:m:kvf:")) != -1) {
		switch (c) {
		case 'o': outdir = optarg; break;
		case 'n': {
			snprintf(net_host, sizeof net_host, "%s", optarg);
			char *p = strrchr(net_host, ':');
			if (p) { *p = 0; snprintf(net_port, sizeof net_port, "%s", p + 1); }
			break;
		}
		case 'i': ipp_uri = optarg; break;
		case 'u': ipp_user = optarg; break;
		case 't': idle = atof(optarg); break;
		case 'U': use_usb = 0; break;
		case 'c': cpu = atoi(optarg); break;
		case 'm': memfile = optarg; break;
		case 'k': keep = 1; break;
		case 'f': sendfile = optarg; break;
		case 'v': verbose++; break;
		default:
			fprintf(stderr, "usage: falcon_lpt [-o DIR] [-i ipp://ADDRESS[:PORT]/printers/NAME] [-u USER] [-n ADDRESS[:PORT]] [-t SECONDS] [-U] [-c CPU] [-m FILE] [-k] [-f FILE] [-v]\n");
			return 2;
		}
	}
	if (sendfile) {
		static uint8_t fb[1 << 20];
		FILE *f = fopen(sendfile, "rb");
		if (!f) { perror(sendfile); return 1; }
		int len = fread(fb, 1, sizeof fb, f), at = 0, urbs = 0, slow = 0;
		fclose(f);
		usb_find();
		if (usb_fd < 0) { fprintf(stderr, "falcon_lpt: no USB printer\n"); return 1; }
		double t0 = now(), st = 0, sub = now();
		while (at < len && usb_fd >= 0) {
			double t = now();
			if (t - st >= 0.25) { st = t; int r = usb_ready(); if (r != was_ready) fprintf(stderr, "at %d: %s (status %02x)\n", at, r ? "ready" : "not ready", usb_status); was_ready = r; }
			int was_out = usb_out;
			if (!was_out) sub = t;
			int w = usb_put(fb + at, len - at);
			if (!usb_out) { urbs++; if (now() - sub > 0.2) slow++; if (usb_urb.status || w != (int)usb_urb.buffer_length) fprintf(stderr, "at %d: transfer of %d took %d, status %d\n", at, usb_urb.buffer_length, w, usb_urb.status); }
			at += w;
		}
		fprintf(stderr, "falcon_lpt: %d of %d bytes in %.1f s, %d transfers, %d slower than 0.2 s\n", at, len, now() - t0, urbs, slow);
		return 0;
	}
	if (cpu >= 0) {
		cpu_set_t set;
		CPU_ZERO(&set);
		CPU_SET(cpu, &set);
		sched_setaffinity(0, sizeof set, &set);
	}
	int mfd = memfile ? open(memfile, O_RDWR) : open("/dev/mem", O_RDWR | O_SYNC);
	if (mfd < 0) { perror("falcon_lpt: open memory"); return 1; }
	mb = mmap(NULL, LPT_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, mfd, memfile ? 0 : LPT_PHYS);
	if (mb == MAP_FAILED) { perror("falcon_lpt: mmap"); return 1; }
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	signal(SIGPIPE, SIG_IGN);
	signal(SIGCHLD, SIG_IGN);                               /* the children that send CUPS jobs */

	/* the core reads HEAD back when it sees us: start with an empty ring.  Memory that
	   never held the ring has no MAGIC and gets both counts from here. */
	unsigned tail;
	if (rd16(0) == MAGIC) tail = rd16(HEAD);
	else { tail = 0; wr16(HEAD, 0); }
	wr16(TAIL, tail);
	wr16(STATUS, 0);
	wr16(0, MAGIC);

	unsigned hb = rd16(HEARTBEAT);
	double beat = 0, last = 0, stat = 0;
	int job = 0, ready = 1;
	enum { TO_FILE, TO_NET, TO_IPP, TO_USB } to = TO_FILE;
	while (!quit) {
		double t = now();
		if (t - beat >= 0.1) {
			beat = t;
			wr16(0, MAGIC);                                  /* another core may have had this memory */
			wr16(HEARTBEAT, ++hb);
		}
		if (use_usb && usb_fd < 0 && !job && t - usb_scan >= 2) { usb_scan = t; usb_find(); }
		if (usb_fd >= 0 && t - stat >= 0.25) {              /* the printer's own lines */
			stat = t;
			ready = usb_ready();
			wr16(STATUS, !ready);
			if (verbose && ready != was_ready) fprintf(stderr, "falcon_lpt: the printer is %s (status %02x)\n", ready ? "ready" : "not ready", usb_status);
			was_ready = ready;
		}
		if (usb_fd < 0 && !ready) { ready = 1; wr16(STATUS, 0); }

		unsigned n = (rd16(HEAD) - tail) & 0xffff;
		if (n > RING_N) {                                   /* not a ring of ours: start over */
			if (verbose) fprintf(stderr, "falcon_lpt: HEAD %04x with TAIL %04x: starting over\n", rd16(HEAD), tail);
			tail = rd16(HEAD);
			wr16(TAIL, tail);
			n = 0;
		}
		if (n) {
			uint8_t buf[RING_N];
			for (unsigned k = 0; k < n; k++) buf[k] = mb[RING + 2 * ((tail + k) % RING_N) + 1];
			if (!job) to = usb_fd >= 0 ? TO_USB : ipp_uri ? TO_IPP : net_host[0] ? TO_NET : TO_FILE;
			int w = 0;
			switch (to) {
			case TO_USB:
				w = usb_fd >= 0 ? (ready || usb_out ? usb_put(buf, n) : 0) : -1;
				if (keep && w > 0) file_put(buf, w);        /* -k: a copy of what the printer was sent */
				break;
			case TO_IPP: w = ipp_put(buf, n); break;
			case TO_NET: w = net_put(buf, n); break;
			default:
				w = file_put(buf, n);
				break;
			}
			if (w < 0) {                                    /* the cable was pulled: the rest goes elsewhere */
				job = 0;
				continue;
			}
			if (w > 0) {
				job = 1;
				last = t;
				tail = (tail + w) & 0xffff;
				wr16(TAIL, tail);
				if (verbose > 1) fprintf(stderr, "falcon_lpt: %d bytes\n", w);
				continue;
			}
		} else if (job && t - last >= idle) {
			job = 0;
			file_end();
			net_end();
			ipp_end();
			if (verbose) fprintf(stderr, "falcon_lpt: job done\n");
		}
		usleep(n ? 20000 : 5000);
	}
	file_end();
	net_end();
	ipp_end();
	wr16(STATUS, 1);
	return 0;
}
