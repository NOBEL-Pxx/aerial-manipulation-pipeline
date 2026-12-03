from PIL import Image
DIR = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch"
im = Image.open(DIR + r"\px29_facade.png").convert("RGB")

# 立面：右侧主楼正面窗带
crop1 = im.crop((1150, 370, 1460, 640)).resize((310*3, 270*3), Image.LANCZOS)
crop1.save(DIR + r"\facade_zoom_29.png")

# 树影 + 地面：SSAO 高频噪点
crop2 = im.crop((200, 560, 480, 700)).resize((280*3, 140*3), Image.LANCZOS)
crop2.save(DIR + r"\ssao_zoom_29.png")

# 楼底接触阴影
crop3 = im.crop((1040, 600, 1500, 730)).resize((460*2, 130*2), Image.LANCZOS)
crop3.save(DIR + r"\contact_zoom_29.png")
print("ok", crop1.size, crop2.size, crop3.size)
