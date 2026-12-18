#!/usr/bin/env python3
"""Explicit C30D full-firmware UART1 installer; no mass erase or option changes.
Back up all 512 KiB twice, erase only sectors overlapped by the image, verify,
then release BOOT0 and GO. Default operation is a read-only plan.
"""
import argparse
from datetime import datetime
from zoneinfo import ZoneInfo
from pathlib import Path
import hashlib
import os
import json
import struct
import sys
ROOT=Path(__file__).resolve().parents[1]
CACHE=Path.home()/'.cache/c30d-tools/serial-loader-1.0.0'
ADDRESS=0x08000000
FLASH_SIZE=512*1024
SECTORS=[16384]*4+[65536]+[131072]*3

def check_image(path):
    data=path.read_bytes()
    if not 8<=len(data)<=FLASH_SIZE: raise ValueError('Image must fit 512 KiB flash')
    sp,reset=struct.unpack_from('<II',data)
    if not (0x20000000<sp<=0x20020000 and sp%8==0):raise ValueError('Invalid SRAM vector')
    if not(reset&1 and ADDRESS<=(reset&~1)<ADDRESS+len(data)):raise ValueError('Invalid reset vector')
    return data

def sectors_for(length):
    total=0;result=[]
    for i,size in enumerate(SECTORS):
        if total>=length:break
        result.append(i);total+=size
    return result

def snapshot(boot,folder):
    folder.mkdir(parents=True,exist_ok=False)
    hashes=[]
    for copy in (1,2):
        image=bytearray()
        for offset in range(0,FLASH_SIZE,32768):
            block=bytes(boot.read_memory_data(ADDRESS+offset,32768))
            if len(block)!=32768:raise RuntimeError('Short backup read; not erasing')
            image.extend(block)
            if len(image)%(128*1024)==0:print(f'Backup {copy}/2: {len(image)//1024}/512 KiB',flush=True)
        backup=folder/f'flash-read{copy}.bin'
        backup.write_bytes(image)
        with backup.open('rb') as saved:os.fsync(saved.fileno())
        hashes.append(hashlib.sha256(image).hexdigest())
    if hashes[0]!=hashes[1]:raise RuntimeError('Backups disagree; not erasing')
    directory_fd=os.open(folder,os.O_RDONLY|os.O_DIRECTORY)
    try:os.fsync(directory_fd)
    finally:os.close(directory_fd)
    return hashes[0]

def program(boot,data,folder):
    sha=snapshot(boot,folder)
    sectors=sectors_for(len(data))
    # Require saved, identical backups before any destructive command.
    old=(folder/'flash-read1.bin').read_bytes()
    assert old==(folder/'flash-read2.bin').read_bytes() and len(old)==FLASH_SIZE
    record={'address':hex(ADDRESS),'flash_size':FLASH_SIZE,'sectors':sectors,
      'backup_sha256':sha,'image_sha256':hashlib.sha256(data).hexdigest(),
      'image_bytes':len(data),'verified':False}
    meta=folder/'metadata.json';meta.write_text(json.dumps(record,indent=2)+'\n')
    print(f'Backups verified: {folder}; erasing sectors {sectors}',flush=True)
    boot.erase_memory(sectors)
    boot.write_memory_data(ADDRESS,data)
    print('Written; reading image back...',flush=True)
    if bytes(boot.read_memory_data(ADDRESS,len(data)))!=data:raise RuntimeError('Verification failed; application not started')
    # Verify untouched sectors, including any parameters beyond our image.
    preserved=sum(SECTORS[i] for i in sectors)
    actual=bytes(boot.read_memory_data(ADDRESS+preserved,FLASH_SIZE-preserved)) if preserved<FLASH_SIZE else b''
    if actual!=old[preserved:]:raise RuntimeError('Untouched flash verification failed')
    record['verified']=True;record['untouched_flash_verified']=True
    meta.write_text(json.dumps(record,indent=2)+'\n')
    print('PASS: firmware and untouched flash verified',flush=True)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port')
    parser.add_argument('--file',type=Path,default=ROOT/'official_c30d/build-ps2/C30D_R3_official.bin')
    parser.add_argument('--baud',type=int,choices=(57600,115200),default=115200)
    parser.add_argument('--flash',action='store_true')
    args=parser.parse_args()
    data=check_image(args.file)
    print(f'Image {len(data)} bytes; sectors {sectors_for(len(data))}',flush=True)
    if not args.flash:print('PLAN ONLY: no port opened');return
    if not args.port:parser.error('--port required')
    sys.path.insert(0,str(CACHE))
    from stm32loader.uart import SerialConnection
    from stm32loader.bootloader import Stm32Bootloader
    conn=SerialConnection(args.port,args.baud,'E')
    conn.reset_active_high=True;conn.boot0_active_low=True
    try:
        conn.connect();conn.timeout=30
        boot=Stm32Bootloader(conn,device_family='F4')
        boot.reset_from_system_memory();version=boot.get();chip=boot.get_id()
        if chip!=0x413:raise RuntimeError(f'Unexpected chip {chip:#x}')
        boot.detect_device();size=boot.get_flash_size()
        if size!=512:raise RuntimeError(f'Unexpected capacity {size}')
        print(f'C30D identified: ID={chip:#x}, {size} KiB, ROM={version:#x}',flush=True)
        stamp=datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d-%H%M%S-%f')
        program(boot,data,ROOT/'serial-backups'/('official-'+stamp))
        conn.enable_boot0(False);boot.go(ADDRESS)
        print('Application started',flush=True)
    finally:conn.disconnect()
if __name__=='__main__':
    try:main()
    except Exception as exc:print(f'FAILED: {exc}',file=sys.stderr);sys.exit(1)
