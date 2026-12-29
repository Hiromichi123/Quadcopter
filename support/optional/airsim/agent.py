"""Local Qwen planner for the isolated AirSim bridge. No arbitrary model-generated commands."""
import hashlib
from pathlib import Path
import sys

from mission_planner.context import Halt
from mission_planner.contract import encode, load_mission, decode
from mission_planner.history import Journal
from mission_planner.models import Chat, PROMPTS
from mission_planner.planner import Planner
from mission_planner.tools import Runner


def add_geometry(obs):
    """Report the dominant image direction, independent of map or waypoint names."""
    for obj in obs.get('objects', []):
        x = round(obj['x'] - obs['width'] / 2)
        y = round(obs['height'] / 2 - obj['y'])
        obj['offset_px'] = {'right': x, 'up': y}
        if abs(x) == abs(y):
            direction = 'ambiguous'
        elif abs(x) > abs(y):
            direction = 'right' if x > 0 else 'left'
        else:
            direction = 'up' if y > 0 else 'down'
        obj['dominant_direction'] = direction


class FlightRunner(Runner):
    name = 'airsim'

    def __init__(self, mission, folder, images):
        super().__init__(mission, allow_sequence=True, sim_dir=folder)
        self.images = images

    def call(self, skill, index, node, remaining):
        if index:
            raise Halt('REPEAT', 'Flight stages are single-use')
        receipt = super().call(skill, index, node, remaining)
        (self.sim_dir / (skill + '.receipt.json')).write_text(encode(receipt))
        if receipt.get('phase') != 'succeeded' or 'sequence' in self.mission.skills[skill]:
            return receipt
        # Retrieve the same ROS image used by AnalyzeScene, even if the aircraft has moved.
        obs = receipt.get('observation', {})
        if obs.get('frame') != 'quad_down' or not obs.get('stamp_ns'):
            raise Halt('NO_IMAGE', 'Missing stamped onboard observation')
        key = str(obs['stamp_ns'])
        with (self.sim_dir/'trace.jsonl').open() as f:
            sample = next((decode(line) for line in f if line.endswith('\n') and
                           decode(line).get('ros_stamp_ns') == key), None)
        if not sample or sample['run'] != self.sim_dir.name or sample['collision']:
            raise Halt('NO_IMAGE', 'No matching onboard sample')
        # PNGs are recorded in ROS optical orientation, before any JPEG compression.
        data = (self.sim_dir / (key+'.png')).read_bytes()
        digest = hashlib.sha256(data).hexdigest()
        self.images[digest] = data
        if len(self.images) > 3:
            del self.images[next(iter(self.images))]
        # Keep geometry deterministic. The mission supplies the camera-to-map convention.
        add_geometry(obs)
        obs.update(image_sha256=digest, cell=sample['cell'], frame_index=sample['i'],
                   flight=sample['run'], altitude=round(sample['h'],3))
        return receipt


class FlightChat(Chat):
    def decide(self, role, context, schema, timeout):
        # llama.cpp applies grammar constraints separately from the user prompt.
        menu = []
        for option in schema['properties']['decision']['anyOf']:
            p = option['properties']
            menu.append({k: v.get('enum', v.get('items',{}).get('enum',v.get('type')))
                         for k,v in p.items()})
        return super().decide(role, dict(context, available_actions=menu), schema, timeout)


def run(path, folder):
    mission = load_mission(path)
    images = {}
    backend = FlightRunner(mission,folder,images)
    PROMPTS['executor'] += """
这是模拟飞行。每次只能从 available_actions 中选择一个工具，列表表示可选值。
observe 会飞往指定的固定视角并拍摄。先观察，再结合图像和像素坐标选择复核位置。
像素原点位于左上，x 向右，y 向下。仅当 submit 可用时提交结论，refs 引用全部相关观测。
最后用 execute_once 完成返航。没有依据时 stop。"""
    from model_route import endpoint
    model = FlightChat(endpoint(),'local',None,None,images)
    trace = Path('/artifacts/agent')/('flight-'+folder.name+'.jsonl')
    trace.parent.mkdir(exist_ok=True)
    with trace.open('x') as stream:
        result = Planner(mission,backend,model,Journal(stream)).run()
    (folder/'result.json').write_text(encode(result))
    print(encode(result),flush=True)
    return 0 if result['status']=='succeeded' else 1


if __name__=='__main__':
    sys.exit(run(sys.argv[1],Path(sys.argv[2])))
