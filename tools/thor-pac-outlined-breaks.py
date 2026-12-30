import importlib.util,struct,sys
sp=importlib.util.spec_from_file_location('m',sys.argv[1]);m=importlib.util.module_from_spec(sp);sp.loader.exec_module(m)
B=0x1000
def run(body,callers,name='_OUTLINED_FUNCTION_37'):
    f=0x40; ws=[0xD503201F]*64
    for at,op in callers: 
        d=(f+(4 if op=='mid' else 0)-at)>>2
        ws[at//4]={'bl':0x94000000|d&0x3ffffff,'mid':0x94000000|d&0x3ffffff,'b':0x14000000|d&0x3ffffff,'cbz':0xB4000000|(d&0x7ffff)<<5,'beq':0x54000000|(d&0x7ffff)<<5,'tbz':0x36000000|(d&0x3fff)<<5}[op]
    for i,w in enumerate(body): ws[f//4+i]=w
    data=bytearray(struct.pack('<64I',*ws)); br=f+4*max(i for i,w in enumerate(body) if (w&0xFFFFFC1F)==0xD61F0000)
    reg=body[(br-f)//4]>>5&31
    return m.verify_outlined_call_thunk(data,B+br,reg,B+f,B+f+4*len(body),name,B,B+256,B,0)
A=0x9100C3E8; M=0xAA1903E0; R=0xD61F0000|23<<5
t=[('real shape',True,([A,M,R],[(0,'bl'),(8,'bl')])),
('no caller',False,([A,M,R],[])),('one b caller',False,([A,M,R],[(0,'bl'),(8,'b')])),('cbz caller',False,([A,M,R],[(0,'bl'),(8,'cbz')])),
('b.eq caller',False,([A,M,R],[(0,'bl'),(8,'beq')])),('tbz caller',False,([A,M,R],[(0,'bl'),(8,'tbz')])),('bl into the middle',False,([A,M,R],[(0,'bl'),(8,'mid')])),
('x23 written: mov',False,([A,0xAA1903F7,R],[(0,'bl')])),('x23 written: jump-table add',False,([A,0x8B090917,R],[(0,'bl')])),
('br not last',False,([A,R,M],[(0,'bl')])),('call inside',False,([A,0xD63F0100,R],[(0,'bl')])),('ret inside',False,([A,0xD65F03C0,R],[(0,'bl')])),
('x30',False,([A,M,0xD61F0000|30<<5],[(0,'bl')])),('x9 is not for this rule',False,([A,M,0xD61F0000|9<<5],[(0,'bl')]))]
bad=0
for n,want,(b,c) in t:
    g=run(b,c); bad+=g!=want; print('ok  ' if g==want else 'BAD ',n,g)
g=run([A,M,R],[(0,'bl')],'_some_function'); bad+=g; print('ok  ' if not g else 'BAD ','other name',g)
sys.exit(bad)
