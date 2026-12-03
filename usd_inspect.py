import sys, io

p = r"C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd"
with open(p, 'rb') as f:
    head = f.read(400)
print('size_bytes =', __import__('os').path.getsize(p))
print('magic      =', head[:8])
print('is_ascii   =', head.lstrip()[:7] in (b'#usda 1', b'#usda 1.'))
print('first120   =', head[:120])
