"""云衍小车 ROS 2 实时 Web 监控与导航控制台 (Mission Control Dashboard).

基于 Python 标准库 http.server + rclpy 实现，无额外前端构建依赖。
提供：
1. 实时 2D 态势画布（激光雷达点云 + 机器人位姿与航向 + 历史轨迹 + Nav2 全局路径）
2. 关键遥测指标卡片（位姿、线/角速度、正前方障碍物距离、安全状态灯）
3. 一键下发 Nav2 目标航点与紧急制动（E-Stop）控制
"""

from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import threading
import time

from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>云衍 ROS 2 自主导航控制台 · Mission Control</title>
<style>
  :root {
    --bg: #0b1120;
    --panel: #111827;
    --panel-border: #1f2937;
    --text: #f3f4f6;
    --muted: #9ca3af;
    --accent: #38bdf8;
    --green: #10b981;
    --amber: #f59e0b;
    --red: #ef4444;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    font-family: "Microsoft YaHei", "Noto Sans CJK SC", system-ui, -apple-system, sans-serif;
    background: radial-gradient(circle at top right, #172554 0%, var(--bg) 50%);
    color: var(--text);
    min-height: 100vh;
    padding: 18px 22px;
  }
  header {
    display: flex; justify-content: space-between; align-items: center;
    padding: 14px 20px; border-radius: 14px;
    background: rgba(17, 24, 39, 0.85); border: 1px solid var(--panel-border);
    margin-bottom: 16px; backdrop-filter: blur(8px);
  }
  .title h1 { font-size: 20px; font-weight: 700; letter-spacing: 0.3px; }
  .title p { font-size: 12px; color: var(--muted); margin-top: 3px; }
  .badges { display: flex; gap: 10px; align-items: center; }
  .badge {
    padding: 6px 12px; border-radius: 999px; font-size: 12px; font-weight: 600;
    border: 1px solid var(--panel-border); background: #0f172a;
  }
  .badge.safe { color: var(--green); border-color: rgba(16,185,129,0.4); background: rgba(16,185,129,0.12); }
  .badge.warn { color: var(--amber); border-color: rgba(245,158,11,0.4); background: rgba(245,158,11,0.12); }
  .badge.danger { color: var(--red); border-color: rgba(239,68,68,0.4); background: rgba(239,68,68,0.15); }
  .grid {
    display: grid; grid-template-columns: 1.55fr 1fr; gap: 16px;
  }
  .card {
    background: rgba(17, 24, 39, 0.88); border: 1px solid var(--panel-border);
    border-radius: 14px; padding: 16px;
  }
  .card h2 {
    font-size: 14px; color: var(--accent); text-transform: uppercase;
    letter-spacing: 0.8px; margin-bottom: 12px; display: flex;
    justify-content: space-between; align-items: center;
  }
  canvas#mapCanvas {
    width: 100%; height: 470px; border-radius: 10px;
    background: #020617; border: 1px solid #1e293b; display: block;
  }
  .kpis {
    display: grid; grid-template-columns: repeat(2, 1fr); gap: 10px; margin-bottom: 14px;
  }
  .kpi {
    background: #0f172a; border: 1px solid #1e293b; border-radius: 10px; padding: 12px;
  }
  .kpi .label { font-size: 11px; color: var(--muted); }
  .kpi .val { font-size: 20px; font-weight: 700; margin-top: 4px; font-variant-numeric: tabular-nums; }
  .kpi .sub { font-size: 11px; color: #64748b; margin-top: 2px; }
  .controls { display: flex; flex-direction: column; gap: 10px; }
  .presets { display: grid; grid-template-columns: repeat(2, 1fr); gap: 8px; }
  button {
    cursor: pointer; border: 1px solid #334155; border-radius: 8px;
    padding: 9px 12px; font-size: 13px; font-weight: 600; color: var(--text);
    background: #1e293b; transition: all 0.15s ease;
  }
  button:hover { background: #334155; border-color: var(--accent); }
  button.primary { background: #0284c7; border-color: #0ea5e9; }
  button.primary:hover { background: #0369a1; }
  button.estop { background: #b91c1c; border-color: #ef4444; width: 100%; padding: 11px; }
  button.estop:hover { background: #991b1b; }
  .goal-form { display: grid; grid-template-columns: repeat(3, 1fr) auto; gap: 8px; }
  input {
    width: 100%; background: #020617; border: 1px solid #334155; color: var(--text);
    border-radius: 8px; padding: 8px 10px; font-size: 13px;
  }
  .logbox {
    margin-top: 12px; background: #020617; border: 1px solid #1e293b;
    border-radius: 8px; padding: 10px; height: 112px; overflow-y: auto;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 12px; color: #cbd5e1;
  }
  .legend { display: flex; gap: 14px; font-size: 11px; color: var(--muted); margin-top: 8px; }
  .dot { display: inline-block; width: 9px; height: 9px; border-radius: 50%; margin-right: 4px; }
</style>
</head>
<body>
<header>
  <div class="title">
    <h1>云衍 ROS 2 自主导航控制台 · Mission Control</h1>
    <p>ROS 2 Humble · Gazebo 8m×8m 仿真环境 · SLAM Toolbox + Nav2 / APF 双方案遥测面板</p>
  </div>
  <div class="badges">
    <span id="connBadge" class="badge">连接中...</span>
    <span id="safetyBadge" class="badge safe">安全巡航 · SAFE</span>
  </div>
</header>

<div class="grid">
  <div class="card">
    <h2>
      <span>实时 2D 态势感知视图 (Odom / Scan / Nav2 Path)</span>
      <span id="frameInfo" style="font-size:11px;color:#94a3b8;text-transform:none;">比例: 8m × 8m 房间</span>
    </h2>
    <canvas id="mapCanvas" width="760" height="470"></canvas>
    <div class="legend">
      <span><i class="dot" style="background:#ef4444;"></i>RPLIDAR 激光点云 (/rpl_scan)</span>
      <span><i class="dot" style="background:#38bdf8;"></i>历史轨迹 (/odom)</span>
      <span><i class="dot" style="background:#10b981;"></i>Nav2 全局规划路径 (/plan)</span>
      <span><i class="dot" style="background:#f59e0b;"></i>机器人当前位姿</span>
    </div>
  </div>

  <div style="display:flex;flex-direction:column;gap:14px;">
    <div class="card">
      <h2>实时遥测指标</h2>
      <div class="kpis">
        <div class="kpi">
          <div class="label">当前位置 (X, Y)</div>
          <div class="val" id="poseXY">0.00, 0.00 m</div>
          <div class="sub" id="poseYaw">航向角 Yaw: 0.0°</div>
        </div>
        <div class="kpi">
          <div class="label">正前方最近障碍</div>
          <div class="val" id="frontDist">-- m</div>
          <div class="sub" id="minDist">360° 最近: -- m</div>
        </div>
        <div class="kpi">
          <div class="label">线速度 Linear X</div>
          <div class="val" id="linVel">0.00 m/s</div>
          <div class="sub">话题: /odom & /cmd_vel</div>
        </div>
        <div class="kpi">
          <div class="label">角速度 Angular Z</div>
          <div class="val" id="angVel">0.00 rad/s</div>
          <div class="sub" id="trailLen">轨迹点数: 0</div>
        </div>
      </div>

      <h2>Nav2 航点控制与急停</h2>
      <div class="controls">
        <div class="presets">
          <button onclick="sendGoal(2.4, 0.3, 0.0)">目标 A · 右侧走廊 (2.4, 0.3)</button>
          <button onclick="sendGoal(2.2, 2.2, 1.57)">目标 B · 右上区域 (2.2, 2.2)</button>
          <button onclick="sendGoal(-2.0, 2.0, 3.14)">目标 C · 左上区域 (-2.0, 2.0)</button>
          <button onclick="sendGoal(0.0, 0.0, 0.0)">目标 O · 返回原点 (0.0, 0.0)</button>
        </div>
        <div class="goal-form">
          <input id="gx" type="number" step="0.1" value="2.4" placeholder="X (m)" />
          <input id="gy" type="number" step="0.1" value="0.3" placeholder="Y (m)" />
          <input id="gyaw" type="number" step="0.1" value="0.0" placeholder="Yaw (rad)" />
          <button class="primary" onclick="sendCustomGoal()">下发目标</button>
        </div>
        <button class="estop" onclick="emergencyStop()">紧急制动 · E-STOP (/cmd_vel = 0)</button>
      </div>
      <div class="logbox" id="logBox">[系统] 控制台就绪，正在接收 ROS 2 实时遥测数据...</div>
    </div>
  </div>
</div>

<script>
const canvas = document.getElementById('mapCanvas');
const ctx = canvas.getContext('2d');
const logBox = document.getElementById('logBox');

function addLog(msg) {
  const ts = new Date().toTimeString().slice(0, 8);
  logBox.innerHTML = `[${ts}] ${msg}<br/>` + logBox.innerHTML;
}

function worldToCanvas(x, y) {
  // 8m x 8m room mapped cleanly into canvas with padding
  const scale = Math.min(canvas.width, canvas.height) / 9.2;
  const cx = canvas.width / 2 + x * scale;
  const cy = canvas.height / 2 - y * scale;
  return [cx, cy, scale];
}

function drawScene(d) {
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  const [ox, oy, scale] = worldToCanvas(0, 0);

  // Draw 1m grid
  ctx.strokeStyle = '#1e293b';
  ctx.lineWidth = 1;
  for (let m = -4; m <= 4; m++) {
    const [gx] = worldToCanvas(m, 0);
    const [, gy] = worldToCanvas(0, m);
    ctx.beginPath(); ctx.moveTo(gx, 10); ctx.lineTo(gx, canvas.height - 10); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(10, gy); ctx.lineTo(canvas.width - 10, gy); ctx.stroke();
  }
  // Room boundary 8m x 8m
  const [x0, y0] = worldToCanvas(-4, 4);
  ctx.strokeStyle = '#475569';
  ctx.lineWidth = 2;
  ctx.strokeRect(x0, y0, 8 * scale, 8 * scale);

  // Global plan (/plan)
  if (d.plan && d.plan.length > 1) {
    ctx.strokeStyle = '#10b981';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    d.plan.forEach((pt, idx) => {
      const [px, py] = worldToCanvas(pt[0], pt[1]);
      if (idx === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    });
    ctx.stroke();
  }

  // Odom trail
  if (d.trail && d.trail.length > 1) {
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 2;
    ctx.beginPath();
    d.trail.forEach((pt, idx) => {
      const [px, py] = worldToCanvas(pt[0], pt[1]);
      if (idx === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    });
    ctx.stroke();
  }

  // LiDAR points
  if (d.scan_pts && d.scan_pts.length > 0) {
    ctx.fillStyle = '#ef4444';
    for (const pt of d.scan_pts) {
      const [px, py] = worldToCanvas(pt[0], pt[1]);
      ctx.fillRect(px - 1.6, py - 1.6, 3.2, 3.2);
    }
  }

  // Robot pose + heading arrow
  const [rx, ry] = worldToCanvas(d.x, d.y);
  ctx.save();
  ctx.translate(rx, ry);
  ctx.rotate(-d.yaw);
  ctx.fillStyle = '#f59e0b';
  ctx.beginPath();
  ctx.arc(0, 0, 9, 0, Math.PI * 2);
  ctx.fill();
  ctx.strokeStyle = '#fef3c7';
  ctx.lineWidth = 2.5;
  ctx.beginPath();
  ctx.moveTo(0, 0);
  ctx.lineTo(15, 0);
  ctx.stroke();
  ctx.restore();
}

async function pollState() {
  try {
    const res = await fetch('/api/state');
    const d = await res.json();
    document.getElementById('connBadge').textContent = 'ROS 2 在线 · LIVE';
    document.getElementById('connBadge').className = 'badge safe';
    document.getElementById('poseXY').textContent = `${d.x.toFixed(2)}, ${d.y.toFixed(2)} m`;
    document.getElementById('poseYaw').textContent = `航向角 Yaw: ${(d.yaw * 180 / Math.PI).toFixed(1)}°`;
    document.getElementById('frontDist').textContent = d.front_dist < 90 ? `${d.front_dist.toFixed(2)} m` : '> 12.0 m';
    document.getElementById('minDist').textContent = d.min_dist < 90 ? `360° 最近: ${d.min_dist.toFixed(2)} m` : '360° 最近: --';
    document.getElementById('linVel').textContent = `${d.v.toFixed(2)} m/s`;
    document.getElementById('angVel').textContent = `${d.w.toFixed(2)} rad/s`;
    document.getElementById('trailLen').textContent = `轨迹点数: ${d.trail.length}`;

    const sb = document.getElementById('safetyBadge');
    if (d.front_dist < 0.38) {
      sb.textContent = '近距脱困 · DEADLOCK';
      sb.className = 'badge danger';
    } else if (d.front_dist < 0.80) {
      sb.textContent = '势场避障 · AVOIDING';
      sb.className = 'badge warn';
    } else {
      sb.textContent = '安全巡航 · SAFE';
      sb.className = 'badge safe';
    }
    drawScene(d);
  } catch (e) {
    document.getElementById('connBadge').textContent = '连接断开';
    document.getElementById('connBadge').className = 'badge danger';
  }
}

async function sendGoal(x, y, yaw) {
  addLog(`下发 Nav2 目标: (${x.toFixed(2)}, ${y.toFixed(2)}, yaw=${yaw.toFixed(2)})`);
  const res = await fetch('/api/goal', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({x, y, yaw})
  });
  const j = await res.json();
  addLog(j.message || '目标已发送');
}

function sendCustomGoal() {
  sendGoal(
    parseFloat(document.getElementById('gx').value),
    parseFloat(document.getElementById('gy').value),
    parseFloat(document.getElementById('gyaw').value)
  );
}

async function emergencyStop() {
  const res = await fetch('/api/estop', {method: 'POST'});
  const j = await res.json();
  addLog(j.message || '已触发急停');
}

setInterval(pollState, 200);
pollState();
</script>
</body>
</html>
"""


class WebDashboardNode(Node):
    """订阅机器人状态并通过内置 HTTP 服务提供可视化 UI 与控制接口."""

    def __init__(self):
        super().__init__('web_dashboard')

        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 8088)
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('scan_topic', '/rpl_scan')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('plan_topic', '/plan')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('goal_action_name', 'navigate_to_pose')

        self.host = self.get_parameter('host').value
        self.port = int(self.get_parameter('port').value)
        odom_topic = self.get_parameter('odom_topic').value
        scan_topic = self.get_parameter('scan_topic').value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        plan_topic = self.get_parameter('plan_topic').value
        self.map_frame = self.get_parameter('map_frame').value
        goal_action = self.get_parameter('goal_action_name').value

        self._lock = threading.Lock()
        self.state = {
            'x': 0.0,
            'y': 0.0,
            'yaw': 0.0,
            'v': 0.0,
            'w': 0.0,
            'front_dist': 99.0,
            'min_dist': 99.0,
            'scan_pts': [],
            'trail': [],
            'plan': [],
            'ts': time.time(),
        }
        self._trail = deque(maxlen=400)

        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.nav_client = ActionClient(self, NavigateToPose, goal_action)

        self.create_subscription(Odometry, odom_topic, self._odom_cb, 10)
        self.create_subscription(LaserScan, scan_topic, self._scan_cb, 10)
        self.create_subscription(Path, plan_topic, self._plan_cb, 10)

        self._start_http_server()
        self.get_logger().info(
            f'Web 控制台已启动: http://localhost:{self.port} '
            f'(odom={odom_topic}, scan={scan_topic})'
        )

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        v = msg.twist.twist.linear.x
        w = msg.twist.twist.angular.z

        with self._lock:
            if not self._trail or math.hypot(
                p.x - self._trail[-1][0], p.y - self._trail[-1][1]
            ) > 0.04:
                self._trail.append([round(p.x, 3), round(p.y, 3)])
            self.state['x'] = float(p.x)
            self.state['y'] = float(p.y)
            self.state['yaw'] = float(yaw)
            self.state['v'] = float(v)
            self.state['w'] = float(w)
            self.state['trail'] = list(self._trail)
            self.state['ts'] = time.time()

    def _scan_cb(self, msg: LaserScan):
        with self._lock:
            rx = self.state['x']
            ry = self.state['y']
            ryaw = self.state['yaw']

        pts = []
        front_min = 99.0
        all_min = 99.0
        angle = msg.angle_min
        step = max(1, len(msg.ranges) // 180)
        for i, r in enumerate(msg.ranges):
            if not (math.isnan(r) or math.isinf(r)) and msg.range_min <= r <= msg.range_max:
                if r < all_min:
                    all_min = r
                if -math.pi / 6.0 <= angle <= math.pi / 6.0 and r < front_min:
                    front_min = r
                if i % step == 0:
                    wx = rx + r * math.cos(ryaw + angle)
                    wy = ry + r * math.sin(ryaw + angle)
                    pts.append([round(wx, 3), round(wy, 3)])
            angle += msg.angle_increment

        with self._lock:
            self.state['front_dist'] = float(front_min)
            self.state['min_dist'] = float(all_min)
            self.state['scan_pts'] = pts

    def _plan_cb(self, msg: Path):
        step = max(1, len(msg.poses) // 120)
        pts = [
            [round(ps.pose.position.x, 3), round(ps.pose.position.y, 3)]
            for ps in msg.poses[::step]
        ]
        with self._lock:
            self.state['plan'] = pts

    def send_nav_goal(self, x: float, y: float, yaw: float) -> str:
        if not self.nav_client.wait_for_server(timeout_sec=1.0):
            return 'Nav2 Action 服务未就绪（请确认运行在 nav2 或 slam 模式）'
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        goal.pose = pose
        self.nav_client.send_goal_async(goal)
        return f'已向 Nav2 下发目标 ({x:.2f}, {y:.2f}, yaw={yaw:.2f})'

    def trigger_estop(self) -> str:
        self.cmd_pub.publish(Twist())
        return '已发布 /cmd_vel 全零急停指令'

    def get_state_json(self) -> bytes:
        with self._lock:
            return json.dumps(self.state).encode('utf-8')

    def _start_http_server(self):
        node_ref = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):  # noqa: A002
                return

            def do_GET(self):
                if self.path in ('/', '/index.html'):
                    body = DASHBOARD_HTML.encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                elif self.path == '/api/state':
                    body = node_ref.get_state_json()
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json')
                    self.send_header('Content-Length', str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                else:
                    self.send_response(404)
                    self.end_headers()

            def do_POST(self):
                length = int(self.headers.get('Content-Length', 0))
                raw = self.rfile.read(length) if length else b'{}'
                if self.path == '/api/goal':
                    payload = json.loads(raw.decode('utf-8') or '{}')
                    msg = node_ref.send_nav_goal(
                        float(payload.get('x', 0.0)),
                        float(payload.get('y', 0.0)),
                        float(payload.get('yaw', 0.0)),
                    )
                    resp = json.dumps({'ok': True, 'message': msg}).encode('utf-8')
                elif self.path == '/api/estop':
                    msg = node_ref.trigger_estop()
                    resp = json.dumps({'ok': True, 'message': msg}).encode('utf-8')
                else:
                    self.send_response(404)
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(resp)))
                self.end_headers()
                self.wfile.write(resp)

        self._server = ThreadingHTTPServer((self.host, self.port), Handler)
        self._http_thread = threading.Thread(
            target=self._server.serve_forever, daemon=True
        )
        self._http_thread.start()

    def shutdown_server(self):
        if hasattr(self, '_server'):
            self._server.shutdown()
            self._server.server_close()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = WebDashboardNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.shutdown_server()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
