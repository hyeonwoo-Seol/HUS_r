"""VO 결과의 조합별 3D·매칭·정보 뷰를 배치합니다. VO 알고리즘은 C++에서 실행합니다."""
from pathlib import Path
import rerun.blueprint as bp
names = ['SIFT_BF','ORB_BF','ALIKED_BF','DISK_BF','ALIKED_LightGlue','DISK_LightGlue']
tabs=[]
for name in names:
    tabs.append(bp.Horizontal(
        bp.Spatial3DView(origin=f'/vo/{name}/world',name='GT / Estimated'),
        bp.Vertical(bp.Spatial2DView(origin=f'/vo/{name}/matches',name='Matches: green=inlier red=rejected yellow=unverified'),
                    bp.TextDocumentView(origin=f'/vo/{name}/info',name='Frame metrics')),
        name=name))
bp.Blueprint(bp.Tabs(*tabs),auto_layout=False,auto_views=False).save("essential_matrix_vo", Path(__file__).resolve().parents[1]/'code/vo_views.rbl')
