"""Compile actual MCU encoder accumulation; verify signs and modulo wrap."""
import ast,re,subprocess,tempfile
from pathlib import Path
r=Path(__file__).resolve().parents[1]
tree=ast.parse((r/'GCC/test_motion.py').read_text())
pre=next(ast.literal_eval(n.value) for n in tree.body if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='pre' for t in n.targets))
s=(r/'BALANCE/balance.c').read_text();m=re.search(r'void Get_Velocity_Form_Encoder\([^)]*\)\s*\{',s);i=m.end();depth=1
while depth:depth+=(s[i]=='{')-(s[i]=='}');i+=1
extra='''
#define R3_ROS_CONTROL
uint32_t r3_encoder_count[4],r3_encoder_ms;
uint32_t getSysTickCnt(void){return 1234;}
'''
test='''
int main(void){
 counts[2]=600;counts[3]=-600;counts[4]=600;counts[5]=-600;
 Get_Velocity_Form_Encoder();for(int i=0;i<4;i++)assert(r3_encoder_count[i]==600);
 assert(r3_encoder_ms==1234);
 counts[2]=-700;counts[3]=700;counts[4]=-700;counts[5]=700;
 Get_Velocity_Form_Encoder();for(int i=0;i<4;i++)assert(r3_encoder_count[i]==UINT32_MAX-99);
 puts("PASS: real encoder accumulator, logical motor polarity, negative counts and modulo wrap");
}
'''
with tempfile.TemporaryDirectory() as td:
 p=Path(td)/'test.c';p.write_text(pre+extra+s[m.start():i]+test)
 subprocess.run(['gcc','-std=c99',str(p),'-lm','-o',td+'/test'],check=True)
 subprocess.run([td+'/test'],check=True)
