/* h FUNCTION OUT: runs one of the camera library's own table builders (Google's liblyric_hwl.so, laid out by prep.py) and
 * writes what it filled in: the sensors' start-up registers and modes. Built static for arm64 and run on the PC with
 * qemu-aarch64 -cpu max,sve-max-vq=1 (the library is built for 128-bit SVE; wider vectors give wrong values silently). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>
#include <signal.h>
#include <ucontext.h>
#define B 0x4000000000ull
#define SZ 0x17a8000ull
#define AR 0x5000000000ull
#define ARS (256ull<<20)
static uint64_t ap=AR;
static struct{uint64_t a;uint64_t n;}*al; static int nal;
static void*my_new(size_t n){uint64_t r=ap; ap+=(n+31)&~15ull; al[nal].a=r; al[nal++].n=n; return (void*)r;}
static void my_del(void*p){(void)p;}
static int ga(char*g){return !*g;} static void gr(char*g){*g=1;}
static char**names;
static void die(uint64_t i,uint64_t lr){printf("STUB %s called from %#llx\n",names[i],(unsigned long long)(lr-B)); fflush(stdout); _exit(3);}
void die2(uint64_t i,uint64_t lr){die(i,lr);} __asm__(".globl tramp\ntramp: mov x0,x17\n mov x1,x30\n b die2\n"); extern void tramp(void);
typedef struct{uint64_t a,b;}two;
static void sg(int n,siginfo_t*i,void*u){ucontext_t*c=u; printf("SIGSEGV pc %#llx lr %#llx addr %p x0 %#llx x1 %#llx x8 %#llx x19 %#llx\n",(unsigned long long)(c->uc_mcontext.pc-B),(unsigned long long)(c->uc_mcontext.regs[30]-B),i->si_addr,(unsigned long long)c->uc_mcontext.regs[0],(unsigned long long)c->uc_mcontext.regs[1],(unsigned long long)c->uc_mcontext.regs[8],(unsigned long long)c->uc_mcontext.regs[19]); fflush(stdout); _exit(4);}
static void sweep(uint64_t a,uint64_t n){for(uint64_t i=0;i+8<=n;i+=8){uint64_t v=*(uint64_t*)(a+i); if(v)printf("  +%#llx: %#llx\n",(unsigned long long)i,(unsigned long long)v);}}
int main(int c,char**v){ struct sigaction sa={0}; sa.sa_sigaction=sg; sa.sa_flags=SA_SIGINFO; sigaction(11,&sa,0); sigaction(10,&sa,0);sigaction(4,&sa,0);
 al=calloc(1<<20,16); names=calloc(32768,8);
 int f=open("img.bin",O_RDONLY); if(mmap((void*)B,SZ,7,MAP_PRIVATE|MAP_FIXED,f,0)!=(void*)B)return 1;
 mmap((void*)AR,ARS,3,MAP_PRIVATE|MAP_ANONYMOUS|MAP_FIXED|MAP_NORESERVE,-1,0);
 uint32_t*T=mmap(0,32768*32,7,MAP_PRIVATE|MAP_ANONYMOUS,-1,0);
 FILE*s=fopen("slots.txt","r"); char nm[4096]; unsigned long long o; int n=0;
 while(fscanf(s,"%llx %4095s",&o,nm)==2){ names[n]=strdup(nm); uint32_t*t=T+n*8; t[0]=0x52800011|(n<<5); t[1]=0x58000050; t[2]=0xd61f0200; *(uint64_t*)(t+3)=(uint64_t)tramp; /* ldr x16,[pc+8] */
  uint64_t a=(uint64_t)t;
  if(!strcmp(nm,"_Znwm")||!strcmp(nm,"malloc")||!strcmp(nm,"_Znam"))a=(uint64_t)my_new; else if(!strncmp(nm,"_ZdlPv",6)||!strcmp(nm,"free")||!strncmp(nm,"_ZdaPv",6))a=(uint64_t)my_del;
  else if(!strcmp(nm,"__cxa_guard_acquire"))a=(uint64_t)ga; else if(!strcmp(nm,"__cxa_guard_release"))a=(uint64_t)gr;
  else if(!strcmp(nm,"memcpy"))a=(uint64_t)memcpy; else if(!strcmp(nm,"memmove"))a=(uint64_t)memmove; else if(!strcmp(nm,"memset"))a=(uint64_t)memset; else if(!strcmp(nm,"strlen"))a=(uint64_t)strlen; else if(!strcmp(nm,"memcmp"))a=(uint64_t)memcmp;
  if(!strcmp(nm,"_ZN5lyric13kChipRevisionE")){static uint32_t rev; rev=getenv("REV")?atoi(getenv("REV")):0; static uint32_t*prev; prev=&rev; a=(uint64_t)&prev;}
  *(uint64_t*)(B+o)=a; n++; }
 __builtin___clear_cache((char*)T,(char*)T+32768*32);
 uint64_t fn=B+strtoull(v[1],0,16), th=c>3?strtoull(v[3],0,16):0; if(!th){th=(uint64_t)my_new(0x4000);memset((void*)th,0,0x4000);} else th+=B;
 uint64_t sret=(uint64_t)my_new(0x4000); memset((void*)sret,0,0x4000); two r;
 {register uint64_t x0 __asm__("x0")=th,x1 __asm__("x1")=0,x2 __asm__("x2")=0,x8 __asm__("x8")=sret,x9 __asm__("x9")=fn;
 __asm__ volatile("blr x9":"+r"(x0),"+r"(x1),"+r"(x2),"+r"(x8),"+r"(x9)::"x3","x4","x5","x6","x7","x10","x11","x12","x13","x14","x15","x16","x17","x30","v0","v1","v2","v3","v4","v5","v6","v7","v16","v17","v18","v19","v20","v21","v22","v23","v24","v25","v26","v27","v28","v29","v30","v31","memory","cc"); r.a=x0;r.b=x1;}
 printf("sret %#llx: %#llx %#llx %#llx\n",(unsigned long long)sret,((unsigned long long*)sret)[0],((unsigned long long*)sret)[1],((unsigned long long*)sret)[2]);
 printf("ret %#llx %#llx; %d allocations, %#llx bytes\n",(unsigned long long)r.a,(unsigned long long)r.b,nal,(unsigned long long)(ap-AR));
 int w=open(v[2],O_CREAT|O_TRUNC|O_WRONLY,0600); uint64_t hd[4]={r.a,r.b,ap-AR,nal}; write(w,hd,32); write(w,al,nal*16); write(w,(void*)AR,ap-AR); write(w,(void*)(B+0x1797000),0x10800); close(w); return 0;}
