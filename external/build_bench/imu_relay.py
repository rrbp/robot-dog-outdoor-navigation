"""Lite3: observe native IMU packets on lo, never bind the vendor UDP port.

Packets are forwarded only while the allowed collector sends fresh probes.
Protocol BBI1: native little-endian IMU payload follows the network-order header.
"""
import argparse
import ctypes as C
import os
import secrets
import select
import socket
import struct
import time

QUERY = struct.Struct('!4sQQ')       # magic, collector nonce, host monotonic t1
REPLY = struct.Struct('!4sQQQQQ')   # magic, nonce, t1, dog monotonic t2,t3,session
DATA = struct.Struct('!4sQQQQ')     # magic, nonce, session, relay sequence, dog RX mono
NATIVE = struct.Struct('<I9f')      # at payload offset 12: uint32 ms + nine floats

def tap():
    s=socket.socket(socket.AF_PACKET,socket.SOCK_DGRAM,socket.htons(0x0800))
    try:
        s.bind(('lo',0))
        # Classic BPF: IPv4 UDP, dst 43897, little-endian uint32 command 0x010901.
        class Ins(C.Structure):
            _fields_=[('op',C.c_ushort),('yes',C.c_ubyte),('no',C.c_ubyte),('k',C.c_uint)]
        class Program(C.Structure):
            _fields_=[('length',C.c_ushort),('instructions',C.POINTER(Ins))]
        ops=[(0x30,0,0,9),(0x15,0,6,17),(0xb1,0,0,0),(0x48,0,0,2),
             (0x15,0,3,43897),(0x40,0,0,8),(0x15,0,1,0x01090100),
             (6,0,0,65535),(6,0,0,0)]
        ins=(Ins*len(ops))(*(Ins(*op) for op in ops))
        s.setsockopt(socket.SOL_SOCKET,26,bytes(Program(len(ops),ins)))
        return s
    except BaseException:
        s.close();raise

def serve(allowed,port):
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    sock.bind(('',port))
    source=None;peer=None;nonce=None;seq=0;session=0;until=0
    try:
        while True:
            if source and time.monotonic()>until:
                source.close();source=None;peer=None
            ready,_,_=select.select([sock]+([source] if source else []),[],[],.5)
            if sock in ready:
                b,a=sock.recvfrom(256);t2=time.monotonic_ns()
                if a[0] not in allowed or len(b)!=QUERY.size:continue
                magic,n,t1=QUERY.unpack(b)
                if magic!=b'BBQ1' or (peer and (a,n)!=(peer,nonce)):continue
                if source is None:
                    source=tap();peer=a;nonce=n;seq=0;session=secrets.randbits(64)
                until=time.monotonic()+3
                sock.sendto(REPLY.pack(b'BBR1',n,t1,t2,time.monotonic_ns(),session),peer)
            if source in ready:
                pkt,addr=source.recvfrom(65535);event=time.monotonic_ns()
                if addr[2]==socket.PACKET_OUTGOING:continue
                off=(pkt[0]&15)*4+8;payload=pkt[off:]
                if len(payload)<12+NATIVE.size or payload[:4]!=b'\x01\x09\x01\x00':continue
                sock.sendto(DATA.pack(b'BBD1',nonce,session,seq,event)+payload,peer);seq+=1
    finally:
        if source:source.close()
        sock.close()

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--allow',action='append',required=True)
    p.add_argument('--port',type=int,default=43970);a=p.parse_args();serve(set(a.allow),a.port)
