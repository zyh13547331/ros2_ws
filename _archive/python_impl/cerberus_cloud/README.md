# 云端商品推荐 API 契约（老板电脑实现）

车端 `cerberus_cloud/cloud_gateway_node.py` 只会发这一个请求，其余全在云端：

```
POST {CLOUD_URL}/ask
Content-Type: application/json

{
  "robot_id": "cerberus_01",
  "session":  "a1b2c3d4e5f6",      // 一次唤醒会话内不变，云端按它存多轮历史
  "text":     "有没有无糖的饮料"    // 已 ASR 的中文文本
}
```

期望响应（6 秒内，超时会触发车端断网兜底）：

```json
{
  "reply": "无糖可乐3排冷柜有，5块5；东方树叶也在冷柜，4块。",
  "audio": "<可选：回复语音 base64>",
  "audio_fmt": "mp3"               // 或 "wav"；缺省 "wav"
}
```

- `reply`：必填。车端原样上网页气泡 + 若没给 audio 则不播声（可只回文本先联调）。
- `audio`：可选。给了车端直接播（mp3 车端 ffmpeg 转 16k）。想省事就先不给，车端只显字。
- 出错/没商品也请回 200 + 一句人话（"这个店里没有哦"），别回 4xx/5xx——车端把非 200 一律当断网播"网络开小差了"。

## 车端行为（你不用管，知道就行）

- 只有「唤醒窗口内 + 不像控制指令」的话才会 POST 过来（唤醒词门控、指令词过滤都在车端）。
- `session` 在每次重新唤醒或 120s 静默后更换；多轮历史云端按 session 存 5 轮足够。
- 窗口内连续问多句只 POST 最新一句。

## 建议实现（30 行起步）

```python
# pip install fastapi uvicorn openai edge-tts  （商品库就是同目录 products.db）
import sqlite3, os
from fastapi import FastAPI
from pydantic import BaseModel
from openai import OpenAI   # base_url 指 deepseek/豆包 均可

app = FastAPI()
llm = OpenAI(base_url="https://api.deepseek.com", api_key=os.environ["LLM_API_KEY"])
SESSIONS = {}   # session -> [(q,a)...]，进程内存即可

class Ask(BaseModel):
    robot_id: str
    session: str
    text: str

@app.post("/ask")
def ask(q: Ask):
    rows = sqlite3.connect("products.db").execute(
        "SELECT name,price,location,pitch FROM products "
        "WHERE products MATCH ? LIMIT 5", (q.text,)).fetchall()
    hist = SESSIONS.setdefault(q.session, [])[-4:]
    prompt = ("你是商场导购乐乐。只根据【商品】回答，推荐≤3个带价格和位置，"
              "无关问题引导回购物，回复≤60字口语化。\n商品：" + str(rows))
    r = llm.chat.completions.create(model="deepseek-chat",
        messages=[{"role": "system", "content": prompt}]
        + [{"role": "user", "content": a} for a in hist]
        + [{"role": "user", "content": q.text}])
    reply = r.choices[0].message.content
    hist.append((q.text, reply))
    return {"reply": reply}   # 先只回文本；TTS 以后加 audio 字段
```

跑：`uvicorn main:app --host 0.0.0.0 --port 8300`
（车端默认 `cloud_url=http://100.120.141.51:8300`，即 tailscale 上你电脑 asus 的地址；改了 IP 用参数覆盖：
`ros2 run cerberus_cloud cloud_gateway_node --ros-args -p cloud_url:=http://<你电脑IP>:8300`）

## 商品库

`products.db`：FTS5 虚表，列 `name, tags, category, content`（content=name+tags+pitch 拼接）。
CSV 导入脚本参考 `TOOLS/` 惯例自己写十行；改价=重导。

## 联调顺序

1. 电脑起服务，本机 `curl -X POST localhost:8300/ask -H 'content-type: application/json' -d '{"robot_id":"t","session":"s","text":"可乐"}'` 通
2. 车上 `curl -X POST http://100.120.141.51:8300/ask ...` 通（防火墙放行 8300）
3. 车端起 `cloud_gateway_node`，`ros2 topic pub /cerberus/voice/status std_msgs/msg/String '{data: "{\"state\":\"awake\",\"window\":6}"}'` 再 pub 一条 consult，`ros2 topic echo /cerberus/voice/reply` 看回包
4. 断网兜底：把 cloud_url 指到不存在的地址，重复 3 → 应 6s 后收到 `source=offline` 且播"网络开小差了"
5. 真人：唤醒→问商品→网页看气泡 + 听声
