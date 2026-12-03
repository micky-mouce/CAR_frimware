import importlib.util
from pathlib import Path
import tempfile,unittest,struct
spec=importlib.util.spec_from_file_location('flash_official',Path(__file__).resolve().parents[1]/'Tools/flash_official.py')
f=importlib.util.module_from_spec(spec);spec.loader.exec_module(f)
class Boot:
 def __init__(self):self.mem=bytearray(b'\xa5'*f.FLASH_SIZE);self.erased=[];self.reads=0
 def read_memory_data(self,addr,n):self.reads+=1;return self.mem[addr-f.ADDRESS:addr-f.ADDRESS+n]
 def erase_memory(self,ss):
  assert self.reads>=32
  self.erased=ss
  start=0
  for i,size in enumerate(f.SECTORS):
   if i in ss:self.mem[start:start+size]=b'\xff'*size
   start+=size
 def write_memory_data(self,addr,data):self.mem[addr-f.ADDRESS:addr-f.ADDRESS+len(data)]=data
class Tests(unittest.TestCase):
 def test_sectors(self):
  self.assertEqual(f.sectors_for(77900),[0,1,2,3,4]);self.assertEqual(f.sectors_for(16384),[0])
 def test_program_preserves_other_sectors(self):
  b=Boot();data=struct.pack('<II',0x20020000,0x08000401)+b'\x42'*77892
  with tempfile.TemporaryDirectory() as td:f.program(b,data,Path(td)/'saved')
  self.assertEqual(b.mem[:len(data)],data);self.assertEqual(b.mem[131072:],b'\xa5'*(f.FLASH_SIZE-131072))
 def test_bad_backup_never_erases(self):
  b=Boot();orig=b.read_memory_data
  def altered(addr,n):
   result=orig(addr,n)
   if b.reads>16:result=bytearray(result);result[0]^=1
   return result
  b.read_memory_data=altered
  with tempfile.TemporaryDirectory() as td:
   with self.assertRaises(RuntimeError):f.program(b,b'anything',Path(td)/'saved')
  self.assertEqual(b.erased,[])
if __name__=='__main__':unittest.main()
