// tb/ttshift: the TT palette reads back what was written (word and byte), one-clock strobes
#include "Vfalcon_ttshift.h"
#include "verilated.h"
#include <cstdio>
static Vfalcon_ttshift *d; static int fails;
static void tick(){ d->clk=0; d->eval(); d->clk=1; d->eval(); }
static unsigned acc(unsigned addr, int we, int u, int l, unsigned din){
	d->bus_cs=1; d->bus_stb=1; d->bus_we=we; d->bus_addr=(addr&0x7FF)>>1; d->bus_uds=u; d->bus_lds=l; d->bus_din=din;
	tick(); d->bus_stb=0; d->bus_we=0;
	for(int i=0;i<8;i++){ if(d->bus_ack){ unsigned v=d->bus_dout; d->bus_cs=0; tick(); tick(); return v; } tick(); }
	printf("no ack at %03x\n",addr); fails++; return 0;
}
static void chk(const char*what, unsigned addr, unsigned want){
	unsigned got=acc(addr,0,1,1,0);
	if(got!=want){ if(fails<12) printf("FAIL %s $FF8%03X: read %04X, want %04X\n",what,addr,got,want); fails++; }
}
int main(int c,char**v){ Verilated::commandArgs(c,v); d=new Vfalcon_ttshift;
	d->reset=1; for(int i=0;i<4;i++)tick(); d->reset=0; for(int i=0;i<4;i++)tick();
	for(int i=0;i<256;i++) acc(0x400+2*i,1,1,1,(i*0x135+0x21)&0xFFF);
	for(int i=0;i<256;i++) chk("word",0x400+2*i,(i*0x135+0x21)&0xFFF);
	for(int i=255;i>=0;i-=7) chk("word, backwards",0x400+2*i,(i*0x135+0x21)&0xFFF);
	// byte writes keep the other half
	acc(0x400+2*5,1,1,1,0x0ABC); acc(0x400+2*9,1,1,1,0x0123);
	acc(0x400+2*5,1,0,1,0x00EF); chk("low byte write",0x400+2*5,0x0AEF);
	acc(0x400+2*9,0,1,1,0);      acc(0x400+2*5,1,1,0,0x0700); chk("high byte write",0x400+2*5,0x07EF);
	// the ST palette is bank 0's 16 entries in STe bit order
	acc(0x240+2*3,1,1,1,0x0F0F); chk("ST write, TT read",0x400+2*3,0x0F0F);
	acc(0x400+2*4,1,1,1,0x0124); acc(0x400+2*200,0,1,1,0); chk("TT write, ST read",0x240+2*4,0x0812);
	printf(fails?"%d FAILED\n":"all pass\n",fails); return fails!=0; }
