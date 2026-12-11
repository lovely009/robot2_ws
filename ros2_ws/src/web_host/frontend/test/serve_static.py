"""浏览器测试静态资产与 FastAPI BFF 服务；没有 ROS 节点或设备依赖。"""
from pathlib import Path
import sys
import tempfile

import uvicorn

package = Path(__file__).resolve().parents[2]
model_root = package.parent / 'robot_description'
sys.path.insert(0, str(package))

from web_host.bff.app import create_app
from web_host.bff.ros_gateway import MockRosGateway
from web_host.motion import MotionJobs

_temp_dir = tempfile.TemporaryDirectory(prefix='web_host_pw_')
_temp_root = Path(_temp_dir.name)
motion_jobs = MotionJobs(
    package / 'action_library',
    profiles_dir=_temp_root / 'motion_mappings',
    models_root=str(model_root / 'models'),
    cache_dir=_temp_root / 'motion_results',
)
app = create_app(
    ros_gateway=MockRosGateway(),
    web_root=package / 'web',
    model_dir=model_root,
    model_url_prefix='/robot_sim',
    motion_data_dir=_temp_root,
    motion_jobs=motion_jobs,
)
try:
    uvicorn.run(app, host='127.0.0.1', port=8092, log_level='warning')
finally:
    motion_jobs.close()
    _temp_dir.cleanup()
