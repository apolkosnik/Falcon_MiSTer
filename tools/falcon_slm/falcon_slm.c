/* falcon_slm - the HPS side of the TT030 core's SLM laser printer (rtl/falcon/falcon_slm.sv).
 *
 * The core's printer on the ACSI bus takes each page from the machine and puts it in a ring
 * in DDR3 at 0x30EC0000 (guest $EC0000); 16-bit words in guest (big endian) byte order:
 *   +$0000 MAGIC $534C ("SL", written here)   +$0002 HEARTBEAT (here, ten a second)
 *   +$0004 HEAD  (core): words put in the ring, a free-running count
 *   +$0006 TAIL  (here): words taken out
 *   +$0008 WIDTH (here): dots per line     +$000A LINES (here)
 *   +$000C PAGES (core): pages that ended whole, a free-running count
 *   +$000E LOST  (core): pages given up: the words since the last whole page are no page
 *   +$0010 CMDS  (core): commands the printer has taken   +$0012 LAST: the last one's first and sixth byte
 *   +$8000 ring entry n at +2*n (0..16383), two bytes of the page
 * The printer is on the bus only while this program's heartbeat runs.
 *
 * Each page is a bitmap at 300 dots per inch, a set bit black.  It goes to
 *   -o DIR                a file DIR/slm-NNNN.pbm, and
 *   -i ipp://HOST[:PORT]/printers/NAME
 *                         a CUPS queue (or any IPP printer that takes PDF), as a one page
 *                         PDF of the bitmap, or
 *   -n ADDRESS[:PORT]     a PCL printer's raw port (9100), as 300 dpi raster graphics.
 * Sending is done by a child process, so the ring is served meanwhile.
 *
 *   falcon_slm [-p WIDTHxLINES] [-o DIR] [-i URI] [-n ADDRESS[:PORT]] [-u USER] [-H] [-c CPU] [-m FILE] [-v]
 *   -p  page size the printer reports (2400x3300: 8 x 11 inches; Atari's driver draws what it is told)
 *   -H  IPP jobs are held in the queue until released there (to try the path without paper)
 *   -m  map FILE instead of /dev/mem (testing)
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>

#define SLM_PHYS   0x30EC0000u
#define SLM_SIZE   0x10000u
#define MAGIC      0x534C
#define HEARTBEAT  0x02
#define HEAD       0x04
#define TAIL       0x06
#define WIDTH      0x08
#define LINES      0x0A
#define PAGES      0x0C
#define LOST       0x0E
#define CMDS       0x10
#define LASTCMD    0x12
#define RING       0x8000u
#define RING_N     16384u

static volatile uint8_t *mb;
static int verbose;
static volatile sig_atomic_t quit;

/* a word the core may be writing: one 16-bit load, taken twice until both agree */
static unsigned rd16(unsigned o)
{
	for (;;) {
		uint16_t a = *(volatile uint16_t *)(mb + o), b = *(volatile uint16_t *)(mb + o);
		if (a == b) return (a & 0xff) << 8 | a >> 8;
	}
}
static void wr16(unsigned o, unsigned v) { *(volatile uint16_t *)(mb + o) = (v & 0xff) << 8 | (v >> 8 & 0xff); }
static void on_signal(int s) { (void)s; quit = 1; }
static double now(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

/* ---- a growing buffer ---- */
struct buf { uint8_t *p; size_t n, cap; };
static void put(struct buf *b, const void *d, size_t n)
{
	if (b->n + n > b->cap) {
		b->cap = (b->n + n) * 2 + 4096;
		b->p = realloc(b->p, b->cap);
		if (!b->p) { perror("falcon_slm: memory"); exit(1); }
	}
	memcpy(b->p + b->n, d, n);
	b->n += n;
}
static void putf(struct buf *b, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
#include <stdarg.h>
static void putf(struct buf *b, const char *fmt, ...)
{
	char t[512];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(t, sizeof t, fmt, ap);
	va_end(ap);
	put(b, t, n);
}

/* PackBits: PDF's RunLengthDecode (eod = 1 adds its end mark) and PCL's raster mode 2 */
static void packbits(struct buf *b, const uint8_t *in, size_t n, int eod)
{
	size_t i = 0;
	while (i < n) {
		size_t run = 1;
		while (i + run < n && run < 128 && in[i + run] == in[i]) run++;
		if (run >= 2) {
			uint8_t t[2] = { (uint8_t)(257 - run), in[i] };
			put(b, t, 2);
			i += run;
		} else {
			size_t lit = 1;
			while (i + lit < n && lit < 128 && !(i + lit + 1 < n && in[i + lit] == in[i + lit + 1])) lit++;
			uint8_t t = lit - 1;
			put(b, &t, 1);
			put(b, in + i, lit);
			i += lit;
		}
	}
	if (eod) { uint8_t t = 128; put(b, &t, 1); }
}

/* the page as a PDF: one image over the whole page, 72/300 point a dot */
static void make_pdf(struct buf *o, const uint8_t *pg, int w, int l)
{
	struct buf img = {0};
	size_t off[6];
	packbits(&img, pg, (size_t)(w / 8) * l, 1);
	double pw = w * 72.0 / 300, ph = l * 72.0 / 300;
	char cs[128];
	int cn = snprintf(cs, sizeof cs, "q %.2f 0 0 %.2f 0 0 cm /I Do Q\n", pw, ph);
	putf(o, "%%PDF-1.4\n%%\xE2\xE3\xCF\xD3\n");
	off[1] = o->n; putf(o, "1 0 obj\n<< /Type /Catalog /Pages 2 0 R >>\nendobj\n");
	off[2] = o->n; putf(o, "2 0 obj\n<< /Type /Pages /Kids [3 0 R] /Count 1 >>\nendobj\n");
	off[3] = o->n; putf(o, "3 0 obj\n<< /Type /Page /Parent 2 0 R /MediaBox [0 0 %.2f %.2f] /Contents 4 0 R"
	                       " /Resources << /XObject << /I 5 0 R >> >> >>\nendobj\n", pw, ph);
	off[4] = o->n; putf(o, "4 0 obj\n<< /Length %d >>\nstream\n%sendstream\nendobj\n", cn, cs);
	/* a set bit is black: Decode turns the sample round */
	off[5] = o->n; putf(o, "5 0 obj\n<< /Type /XObject /Subtype /Image /Width %d /Height %d /ColorSpace /DeviceGray"
	                       " /BitsPerComponent 1 /Decode [1 0] /Filter /RunLengthDecode /Length %zu >>\nstream\n", w, l, img.n);
	put(o, img.p, img.n);
	putf(o, "\nendstream\nendobj\n");
	size_t xref = o->n;
	putf(o, "xref\n0 6\n0000000000 65535 f \n");
	for (int i = 1; i <= 5; i++) putf(o, "%010zu 00000 n \n", off[i]);
	putf(o, "trailer\n<< /Size 6 /Root 1 0 R >>\nstartxref\n%zu\n%%%%EOF\n", xref);
	free(img.p);
}

/* the page as PCL: 300 dpi raster from the top left of the printable area */
static void make_pcl(struct buf *o, const uint8_t *pg, int w, int l)
{
	int bpl = w / 8, blank = 0;
	/* the paper by the page's length: over 11 inches is A4 (26), else Letter (2), so that the
	   printer's own default paper does not decide where the image sits */
	putf(o, "\033E\033&l%dA\033&l0O\033&l0E\033*t300R\033*p0x0Y\033*r1A\033*b2M", l > 3300 ? 26 : 2);
	for (int y = 0; y < l; y++) {
		const uint8_t *row = pg + (size_t)y * bpl;
		int n = bpl;
		while (n > 0 && row[n - 1] == 0) n--;
		if (n == 0) { blank++; continue; }
		if (blank) putf(o, "\033*b%dY", blank);
		blank = 0;
		struct buf r = {0};
		packbits(&r, row, n, 0);
		putf(o, "\033*b%zuW", r.n);
		put(o, r.p, r.n);
		free(r.p);
	}
	putf(o, "\033*rC\f\033E");
}

static int dial(const char *host, const char *port)
{
	struct addrinfo hints = {0}, *res, *a;
	hints.ai_socktype = SOCK_STREAM;
	int e = getaddrinfo(host, port, &hints, &res), fd = -1;
	if (e) { fprintf(stderr, "falcon_slm: %s: %s\n", host, gai_strerror(e)); return -1; }
	for (a = res; a; a = a->ai_next) {
		fd = socket(a->ai_family, a->ai_socktype, a->ai_protocol);
		if (fd < 0) continue;
		if (connect(fd, a->ai_addr, a->ai_addrlen) == 0) break;
		close(fd);
		fd = -1;
	}
	freeaddrinfo(res);
	if (fd < 0) fprintf(stderr, "falcon_slm: %s:%s: %s\n", host, port, strerror(errno));
	return fd;
}
static int send_all(int fd, const uint8_t *p, size_t n)
{
	while (n) {
		ssize_t w = write(fd, p, n);
		if (w < 0) { if (errno == EINTR) continue; return -1; }
		p += w; n -= w;
	}
	return 0;
}

/* ---- IPP Print-Job (RFC 8011) over HTTP ---- */
static void ipp_attr(struct buf *b, int tag, const char *name, const char *val)
{
	uint8_t h[3] = { tag, strlen(name) >> 8, strlen(name) };
	put(b, h, 3); put(b, name, strlen(name));
	uint8_t v[2] = { strlen(val) >> 8, strlen(val) };
	put(b, v, 2); put(b, val, strlen(val));
}
static int hold;
static int ipp_print(const char *uri, const char *user, const char *name, const struct buf *doc)
{
	char host[256], port[16] = "631", path[512] = "/";
	const char *p = strstr(uri, "://");
	if (!p) { fprintf(stderr, "falcon_slm: %s is not an ipp:// address\n", uri); return -1; }
	p += 3;
	const char *sl = strchr(p, '/');
	snprintf(host, sizeof host, "%.*s", (int)(sl ? sl - p : (long)strlen(p)), p);
	if (sl) snprintf(path, sizeof path, "%s", sl);
	char *c = strrchr(host, ':');
	if (c) { *c = 0; snprintf(port, sizeof port, "%s", c + 1); }

	struct buf r = {0}, h = {0};
	static const uint8_t head[] = { 1, 1, 0x00, 0x02, 0, 0, 0, 1, 0x01 };   /* IPP 1.1, Print-Job, request 1, operation attributes */
	put(&r, head, sizeof head);
	ipp_attr(&r, 0x47, "attributes-charset", "utf-8");
	ipp_attr(&r, 0x48, "attributes-natural-language", "en");
	ipp_attr(&r, 0x45, "printer-uri", uri);
	ipp_attr(&r, 0x42, "requesting-user-name", user);
	ipp_attr(&r, 0x42, "job-name", name);
	ipp_attr(&r, 0x49, "document-format", "application/pdf");
	if (hold) {                                       /* job attributes */
		uint8_t g = 0x02;
		put(&r, &g, 1);
		ipp_attr(&r, 0x44, "job-hold-until", "indefinite");
	}
	uint8_t end = 0x03;
	put(&r, &end, 1);
	putf(&h, "POST %s HTTP/1.1\r\nHost: %s:%s\r\nContent-Type: application/ipp\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n",
	     path, host, port, r.n + doc->n);

	int fd = dial(host, port), rc = -1;
	if (fd < 0) return -1;
	if (send_all(fd, h.p, h.n) || send_all(fd, r.p, r.n) || send_all(fd, doc->p, doc->n))
		fprintf(stderr, "falcon_slm: %s: %s\n", uri, strerror(errno));
	else {
		/* the answer: an HTTP status, and after the blank line the IPP status in bytes 2-3 */
		uint8_t a[4096];
		size_t n = 0;
		ssize_t k;
		while (n < sizeof a - 1 && (k = read(fd, a + n, sizeof a - 1 - n)) > 0) n += k;
		a[n] = 0;
		char *body = strstr((char *)a, "\r\n\r\n");
		int http = n > 12 ? atoi((char *)a + 9) : 0;
		if (http == 100 && body) {                    /* 100 Continue, then the real answer */
			char *nx = strstr(body + 4, "HTTP/");
			if (nx) { http = atoi(nx + 9); body = strstr(nx, "\r\n\r\n"); }
		}
		if (http != 200 || !body || (size_t)(body + 8 - (char *)a) > n)
			fprintf(stderr, "falcon_slm: %s: HTTP answer %d\n", uri, http);
		else {
			unsigned st = (uint8_t)body[6] << 8 | (uint8_t)body[7];
			if (st >= 0x0100) fprintf(stderr, "falcon_slm: %s: IPP status %04x\n", uri, st);
			else rc = 0;
		}
	}
	close(fd);
	free(r.p); free(h.p);
	return rc;
}

static const char *outdir, *ipp_uri, *user = "atari";
static char net_host[256], net_port[16] = "9100";

/* a whole page: files here, the network in a child so that the ring is served meanwhile */
static void page_out(const uint8_t *pg, int w, int l, int no)
{
	if (outdir) {
		char name[1024];
		snprintf(name, sizeof name, "%s/slm-%04d.pbm", outdir, no);
		FILE *f = fopen(name, "wb");
		if (!f) fprintf(stderr, "falcon_slm: %s: %s\n", name, strerror(errno));
		else {
			fprintf(f, "P4\n%d %d\n", w, l);
			if (fwrite(pg, 1, (size_t)(w / 8) * l, f) != (size_t)(w / 8) * l || fclose(f)) fprintf(stderr, "falcon_slm: %s: short write\n", name);
			else if (verbose) fprintf(stderr, "falcon_slm: page %d in %s\n", no, name);
		}
	}
	if (!ipp_uri && !net_host[0]) return;
	pid_t pid = fork();
	if (pid < 0) { perror("falcon_slm: fork"); return; }
	if (pid) return;
	int rc = 0;
	if (ipp_uri) {
		struct buf pdf = {0};
		char name[64];
		snprintf(name, sizeof name, "Atari SLM page %d", no);
		make_pdf(&pdf, pg, w, l);
		rc = ipp_print(ipp_uri, user, name, &pdf);
		if (!rc && verbose) fprintf(stderr, "falcon_slm: page %d sent to %s (%zu bytes of PDF)\n", no, ipp_uri, pdf.n);
	}
	if (net_host[0]) {
		struct buf pcl = {0};
		make_pcl(&pcl, pg, w, l);
		int fd = dial(net_host, net_port);
		if (fd < 0 || send_all(fd, pcl.p, pcl.n)) { rc = 1; fprintf(stderr, "falcon_slm: page %d not sent to %s\n", no, net_host); }
		else if (verbose) fprintf(stderr, "falcon_slm: page %d sent to %s:%s (%zu bytes of PCL)\n", no, net_host, net_port, pcl.n);
		if (fd >= 0) close(fd);
	}
	_exit(rc != 0);
}

int main(int argc, char **argv)
{
	const char *memfile = NULL, *pdffile = NULL;
	int c, cpu = -1, width = 2400, lines = 3300;

	while ((c = getopt(argc, argv, "p:o:i:n:u:c:m:vP:H")) != -1) {
		switch (c) {
		case 'p': if (sscanf(optarg, "%dx%d", &width, &lines) != 2) { fprintf(stderr, "falcon_slm: -p WIDTHxLINES\n"); return 1; } break;
		case 'o': outdir = optarg; break;
		case 'i': ipp_uri = optarg; break;
		case 'n': {
			snprintf(net_host, sizeof net_host, "%s", optarg);
			char *p = strrchr(net_host, ':');
			if (p) { *p = 0; snprintf(net_port, sizeof net_port, "%s", p + 1); }
			break;
		}
		case 'u': user = optarg; break;
		case 'c': cpu = atoi(optarg); break;
		case 'm': memfile = optarg; break;
		case 'v': verbose = 1; break;
		case 'P': pdffile = optarg; break;
		case 'H': hold = 1; break;
		default:
			fprintf(stderr, "usage: falcon_slm [-p WIDTHxLINES] [-o DIR] [-i ipp://HOST/printers/NAME] [-n ADDRESS[:PORT]] [-u USER] [-H] [-c CPU] [-m FILE] [-v]\n"
			                "       falcon_slm -P FILE.pbm [-i ...] [-n ...]    send a page from a file and stop\n");
			return 1;
		}
	}
	width &= ~31; lines &= ~3;
	if (width < 32 || width > 2400 || lines < 4 || lines > 8000) { fprintf(stderr, "falcon_slm: page size up to 2400x8000\n"); return 1; }
	size_t size = (size_t)(width / 8) * lines;
	signal(SIGPIPE, SIG_IGN);

	if (pdffile) {       /* a page from a P4 file, to try the printing path without the core */
		FILE *f = fopen(pdffile, "rb");
		int w, l;
		if (!f || fscanf(f, "P4 %d %d", &w, &l) != 2 || fgetc(f) == EOF) { fprintf(stderr, "falcon_slm: %s is not a raw PBM\n", pdffile); return 1; }
		size_t n = (size_t)((w + 7) / 8) * l;
		uint8_t *pg = malloc(n);
		if (w % 8 || fread(pg, 1, n, f) != n) { fprintf(stderr, "falcon_slm: %s: short, or a width that is no multiple of 8\n", pdffile); return 1; }
		verbose = 1;
		if (outdir) {
			struct buf pdf = {0};
			char name[1024];
			make_pdf(&pdf, pg, w, l);
			snprintf(name, sizeof name, "%s/slm-test.pdf", outdir);
			FILE *o = fopen(name, "wb");
			if (o) { fwrite(pdf.p, 1, pdf.n, o); fclose(o); fprintf(stderr, "falcon_slm: %s\n", name); }
			outdir = NULL;
		}
		page_out(pg, w, l, 1);
		int st = 0;
		while (wait(&st) > 0) ;
		return WIFEXITED(st) ? WEXITSTATUS(st) : 1;
	}

	if (cpu >= 0) {
		cpu_set_t set;
		CPU_ZERO(&set);
		CPU_SET(cpu, &set);
		sched_setaffinity(0, sizeof set, &set);
	}
	int mfd = memfile ? open(memfile, O_RDWR) : open("/dev/mem", O_RDWR | O_SYNC);
	if (mfd < 0) { perror("falcon_slm: open memory"); return 1; }
	mb = mmap(NULL, SLM_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, mfd, memfile ? 0 : SLM_PHYS);
	if (mb == MAP_FAILED) { perror("falcon_slm: mmap"); return 1; }
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);

	/* the core reads HEAD back when it sees us: start with an empty ring.  Memory that
	   never held the ring has no MAGIC and gets its counts from here. */
	unsigned tail, pages, lost;
	if (rd16(0) == MAGIC) tail = rd16(HEAD);
	else { tail = 0; wr16(HEAD, 0); wr16(PAGES, 0); wr16(LOST, 0); }
	pages = rd16(PAGES); lost = rd16(LOST);
	wr16(TAIL, tail);
	wr16(WIDTH, width);
	wr16(LINES, lines);
	wr16(0, MAGIC);

	uint8_t *pg = malloc(size);
	size_t got = 0, over = 0;
	unsigned hb = rd16(HEARTBEAT);
	double beat = 0;
	int no = 0;
	unsigned cmds = rd16(CMDS);
	if (verbose) fprintf(stderr, "falcon_slm: a %dx%d page; waiting for the core\n", width, lines);
	while (!quit) {
		double t = now();
		if (t - beat >= 0.1) {
			beat = t;
			wr16(0, MAGIC);                                  /* another core may have had this memory */
			wr16(WIDTH, width);
			wr16(LINES, lines);
			wr16(HEARTBEAT, ++hb);
			while (waitpid(-1, NULL, WNOHANG) > 0) ;
			unsigned nc = rd16(CMDS);
			if (verbose && nc != cmds) { cmds = nc; unsigned l = rd16(LASTCMD); fprintf(stderr, "falcon_slm: %u commands; the last %02x .. %02x\n", nc, l >> 8, l & 0xff); }
		}
		/* the counts first: each is written after the last word of its page */
		unsigned np = rd16(PAGES), nl = rd16(LOST), head = rd16(HEAD);
		if (((head - tail) & 0xffff) > RING_N) {             /* not our ring: start again */
			tail = head; got = over = 0; pages = np; lost = nl;
			wr16(TAIL, tail);
			continue;
		}
		int moved = head != tail;
		while (tail != head) {
			const volatile uint8_t *e = mb + RING + 2 * (tail % RING_N);
			if (got + 2 <= size) { pg[got] = e[0]; pg[got + 1] = e[1]; got += 2; }
			else over += 2;
			tail = (tail + 1) & 0xffff;
		}
		if (moved) wr16(TAIL, tail);
		if (nl != lost) {
			lost = nl;
			if (verbose) fprintf(stderr, "falcon_slm: a page was given up after %zu of %zu bytes\n", got + over, size);
			got = over = 0;
		}
		if (np != pages) {
			pages = np;
			no++;
			if (got != size || over) fprintf(stderr, "falcon_slm: page %d came as %zu bytes, not %zu\n", no, got + over, size);
			if (got < size) memset(pg + got, 0, size - got);
			page_out(pg, width, lines, no);
			got = over = 0;
		}
		if (!moved) usleep(2000);
	}
	wr16(0, 0);
	return 0;
}
