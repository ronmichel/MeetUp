"""Bounded PNG decoder for noninterlaced TomTom 256/512px tiles; no dependencies."""
import struct
import zlib


def paeth(a,b,c):
    p=a+b-c;pa,pb,pc=abs(p-a),abs(p-b),abs(p-c)
    return a if pa<=pb and pa<=pc else b if pb<=pc else c


def decode(data):
    if not data.startswith(b'\x89PNG\r\n\x1a\n'): raise ValueError('invalid PNG signature')
    if len(data)>8*1024*1024: raise ValueError('PNG tile too large')
    pos=8;header=None;palette=None;alpha=b'';compressed=bytearray();ended=False
    seen_alpha=False;seen_idat=False;finished_idat=False
    while pos+12<=len(data):
        size=struct.unpack_from('>I',data,pos)[0];kind=data[pos+4:pos+8];end=pos+12+size
        if end>len(data): raise ValueError('truncated PNG chunk')
        chunk=data[pos+8:pos+8+size];crc=struct.unpack_from('>I',data,pos+8+size)[0]
        if zlib.crc32(kind+chunk)&0xffffffff!=crc: raise ValueError('invalid PNG CRC')
        if header is None and kind!=b'IHDR': raise ValueError('PNG header must be first')
        if seen_idat and kind!=b'IDAT': finished_idat=True
        if kind==b'IHDR':
            if header is not None or size!=13 or pos!=8: raise ValueError('invalid PNG header')
            header=struct.unpack('>IIBBBBB',chunk)
        elif kind==b'PLTE':
            if palette is not None or seen_idat or seen_alpha: raise ValueError('invalid PNG palette order')
            palette=chunk
        elif kind==b'tRNS':
            if seen_alpha or seen_idat or not chunk or (header[3]==3 and palette is None): raise ValueError('invalid PNG transparency order')
            alpha=chunk;seen_alpha=True
        elif kind==b'IDAT':
            if finished_idat: raise ValueError('nonconsecutive PNG image data')
            compressed.extend(chunk);seen_idat=True
        elif kind==b'IEND':
            if size or end!=len(data) or not seen_idat: raise ValueError('invalid PNG end')
            ended=True;break
        elif kind[0]&32==0: raise ValueError('unsupported PNG critical chunk')
        pos=end
    if header is None or not ended: raise ValueError('incomplete PNG')
    w,h,depth,ctype,comp,filt,interlace=header
    if (w,h) not in ((256,256),(512,512)) or comp or filt or interlace: raise ValueError('unsupported PNG dimensions or format')
    channels={0:1,2:3,3:1,4:2,6:4}.get(ctype)
    if not channels or (depth!=8 if ctype not in (0,3) else depth not in (1,2,4,8)): raise ValueError('unsupported PNG color format')
    if palette is not None and (not palette or len(palette)%3 or len(palette)>768 or ctype in (0,4)): raise ValueError('invalid PNG palette')
    if ctype==3 and (not palette or len(palette)//3>1<<depth or len(alpha)>len(palette)//3): raise ValueError('invalid PNG palette')
    if alpha and ((ctype==2 and len(alpha)!=6) or (ctype==0 and len(alpha)!=2) or ctype in (4,6)): raise ValueError('invalid PNG transparency')
    stride=(w*channels*depth+7)//8;bpp=max(1,(channels*depth+7)//8);expected=h*(stride+1)
    try:
        dec=zlib.decompressobj();raw=dec.decompress(compressed,expected+1)
    except zlib.error:
        raise ValueError('invalid PNG compressed data') from None
    if len(raw)!=expected or not dec.eof or dec.unused_data or dec.unconsumed_tail: raise ValueError('invalid PNG compressed data')
    previous=bytearray(stride);out=bytearray();pos=0
    transparent=struct.unpack('>HHH',alpha) if ctype==2 and alpha else struct.unpack('>H',alpha)[0] if ctype==0 and alpha else None
    if ctype==0 and transparent is not None and transparent >= 1<<depth: raise ValueError('invalid PNG transparency sample')
    if ctype==2 and transparent is not None and any(v>=1<<depth for v in transparent): raise ValueError('invalid PNG transparency sample')
    for _ in range(h):
        f=raw[pos];row=bytearray(raw[pos+1:pos+1+stride]);pos+=stride+1
        if f>4: raise ValueError('invalid PNG filter')
        if f:
            for i in range(stride):
                a=row[i-bpp] if i>=bpp else 0;b=previous[i];c=previous[i-bpp] if i>=bpp else 0
                pred=a if f==1 else b if f==2 else (a+b)//2 if f==3 else paeth(a,b,c)
                row[i]=(row[i]+pred)&255
        if ctype==6: out.extend(row)
        elif ctype==2:
            for i in range(0,len(row),3):
                rgb=row[i:i+3];out.extend(rgb);out.append(0 if transparent==tuple(rgb) else 255)
        elif ctype==4:
            for i in range(0,len(row),2):
                grey,a=row[i:i+2];out.extend((grey,grey,grey,a))
        else:
            for i in range(w):
                bit=i*depth;index=(row[bit//8]>>(8-depth-bit%8))&((1<<depth)-1)
                if ctype==0:
                    grey=index*255//((1<<depth)-1);out.extend((grey,grey,grey,0 if index==transparent else 255));continue
                if index*3+2>=len(palette): raise ValueError('invalid PNG palette index')
                out.extend(palette[index*3:index*3+3]);out.append(alpha[index] if index<len(alpha) else 255)
        previous=row
    return bytes(out)
