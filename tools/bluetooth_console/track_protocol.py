"""红外规则与状态机参数。规则位置为物理左到右L1~L8，不是未经确认的接线顺序。"""
from protocol import scaled_number

RULE_NAMES = ('居中直行', '左拐角', '右拐角', '偏左（仅观察）', '偏右（仅观察）')
STATES = ('停止', '航向保持直行', '确认左拐角', '确认右拐角', '减速前移', '执行转向', '重新找线', '离开拐角／重新解锁', '故障停车')
ERRORS = ('无', '灰度无效或过期', '持续丢线', '规则冲突', '转弯流程超时', '底盘故障')
DEFAULT_TRACK = [0,0,100,40,0,80,150,300,400,8000,1000,3000,90000,
                 255,24,239,15,247,240,231,6,231,96,0,200,600,350,30000,120000,350,1000]
MINIMUM = [0,0,1,1,0,20,50,100,100,1000,500,0,45000]+[0]*11+[50,500,0,100,100,100,0]
MAXIMUM = [1,1,500,500,100000,2000,3000,5000,5000,30000,15000,15000,135000]+[255]*10+[100000,3000,8000,1500,180000,720000,3000,15000]
# (报文字段下标，界面标题，界面缩放系数)
PARAMETERS = ((2,'直行速度（计数/10ms）',1),(3,'转弯／找线速度',1),
              (4,'确认拐角后前移计数',1),(5,'拐角连续确认（ms）',1),
              (6,'重新见线稳定（ms）',1),(7,'解锁连续稳定（ms）',1),
              (8,'丢线／位置无效（ms）',1),(9,'完整转弯超时（ms）',1),
              (10,'航向允许误差（°）',1000),(11,'最大纠偏角（±°）',1000),
              (12,'转弯角度（°）',1000),(23,'解锁前移计数',1),
              (24,'转弯到位连续稳定（ms）',1),(25,'有效线黑度总和下限',1),
              (26,'居中位置死区（±）',1),(27,'纠偏角速度上限（°/s）',1000),
              (28,'纠偏角加速度（°/s²）',1000),(29,'平滑最短时间（ms）',1),
              (30,'角度灵敏度（°/1000位置单位）',1000))

def validate_track(values):
    if len(values) != 31: raise ValueError('新版循迹参数应为31项，请使用配套固件和上位机')
    v = [scaled_number(x, MINIMUM[i], MAXIMUM[i], 1) for i,x in enumerate(values)]
    if v[3] > v[2]: raise ValueError('转弯速度不能高于直行速度')
    if v[9] <= v[6] + v[7] + v[24]: raise ValueError('流程超时必须大于转弯到位、见线稳定与解锁稳定时间之和')
    for i in range(5):
        care, black = v[13+2*i:15+2*i]
        if black & ~care or (care and not black) or (i < 3 and not care):
            raise ValueError(f'{RULE_NAMES[i]}：需至少要求一路黑色；仅偏左/偏右可全设“不关心”以禁用')
    for a,b in ((1,2),(3,4)):
        ca,ba=v[13+2*a:15+2*a]; cb,bb=v[13+2*b:15+2*b]
        if ca and cb and not ((ba ^ bb) & ca & cb):
            raise ValueError(f'{RULE_NAMES[a]}与{RULE_NAMES[b]}可能同时触发，请至少设置一处相反条件')
    return v

def track_command(values):
    return 'TRACK CONFIG3 ' + ','.join(map(str,validate_track(values)))

def rule_cells(care, black):
    return ['不关心' if not care & 1<<i else '黑' if black & 1<<i else '白' for i in range(8)]

def rule_masks(cells):
    care=black=0
    for i,x in enumerate(cells):
        if x not in ('黑','白','不关心'): raise ValueError('规则只能选择黑、白、不关心')
        if x != '不关心': care |= 1<<i
        if x == '黑': black |= 1<<i
    return care,black

def mapped_mask(raw_mask, reverse):
    return sum(1<<i for i in range(8) if raw_mask & 1<<(7-i if reverse else i))

def matched_rules(mask, values):
    return [i for i in range(5) if values[13+2*i] and
            mask & values[13+2*i] == values[14+2*i]]


def upgrade_track_draft(values):
    """只迁移电脑上的旧草稿；旧板端遥测不能伪装成新协议。"""
    if isinstance(values,list) and len(values) in (24,30):
        values=list(values)+DEFAULT_TRACK[len(values):]
    return validate_track(values)
