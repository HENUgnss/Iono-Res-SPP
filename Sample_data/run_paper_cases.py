"""Check and reproduce the three bundled reference cases. Python 3.9+."""
from pathlib import Path
import argparse,csv,gzip,hashlib,json,math,os,subprocess
from datetime import datetime,timezone
ROOT=Path(__file__).resolve().parent.parent
if os.name=='nt' and not str(ROOT).startswith('\\\\?\\'):
    ROOT=Path('\\\\?\\UNC\\'+str(ROOT)[2:] if str(ROOT).startswith('\\\\') else '\\\\?\\'+str(ROOT))
SAMPLE=ROOT/'Sample_data'
METHODS=['OFF','GPSK','BDGIM','NeQuick-G','NTCM-G','IRTG','UADG','SBAS-M122','IF12']
DIRECTORIES={'phone':'Redmi_K60Ultra_20261106','tow2':'TOW2_2024_260','hkkt':'HKKT_2001_074'}
def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()
def read_csv(path):
    opener=gzip.open if path.suffix=='.gz' else open
    with opener(path,'rt',encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def p95(values):
    a=sorted(abs(float(x)) for x in values)
    if not a:raise ValueError('No valid values')
    h=(len(a)-1)*.95;i=math.floor(h);j=math.ceil(h)
    return a[i]+(a[j]-a[i])*(h-i)
def rms(values):return math.sqrt(sum(v*v for v in values)/len(values))
def close(a,b,tol=1e-8):
    if not math.isfinite(a) or abs(a-float(b))>tol:raise ValueError('Numerical mismatch: '+str((a,b)))
def validate(case):
    inputs=json.loads((SAMPLE/'inputs_manifest.json').read_text(encoding='utf8'))['files']
    chosen=[(SAMPLE/n,item) for n,item in inputs.items() if item['case']==case]
    for p,item in chosen:
        if digest(p)!=item['sha256']:raise ValueError('Input hash mismatch: '+str(p))
        if p.stat().st_size!=item['bytes']:raise ValueError('Input size mismatch: '+str(p))
    folder=SAMPLE/'outputs'/DIRECTORIES[case]
    manifest=json.loads((folder/'manifest.json').read_text(encoding='utf8'))
    for name,expected in manifest['files'].items():
        if digest(folder/name)!=expected:raise ValueError('Reference hash mismatch: '+str(folder/name))
    if case=='hkkt':
        config=(SAMPLE/'hkkt/roti_precise_configuration.native').read_text().splitlines()
        if config[0]!='IONOSPP_ROTI_PRECISE_V1' or len(config)!=15:raise ValueError('Unexpected native configuration')
        for i in (11,13,14):
            if not (ROOT/config[i]).is_file():raise FileNotFoundError(config[i])
    figures=json.loads((SAMPLE/'figure/manifest.json').read_text(encoding='utf8'))
    for name,item in figures['figures'].items():
        if digest(SAMPLE/'figure'/name)!=item['sha256']:raise ValueError('Reference figure mismatch: '+name)
        caption=(SAMPLE/'figure'/(Path(name).stem+'_caption.txt')).read_text(encoding='utf8').rstrip()
        if caption!=item['caption'].rstrip():raise ValueError('Reference caption mismatch: '+name)
    return {'input_files':len(chosen),'reference_files':len(manifest['files']),'reference_figures':5}
def verify_phone(folder):
    reference=json.loads((folder/'reference.json').read_text())
    ref=reference['reference_ecef_m'];lat=math.radians(reference['reference_latitude_deg']);lon=math.radians(reference['reference_longitude_deg'])
    R=[[-math.sin(lon),math.cos(lon),0],[-math.sin(lat)*math.cos(lon),-math.sin(lat)*math.sin(lon),math.cos(lat)],[math.cos(lat)*math.cos(lon),math.cos(lat)*math.sin(lon),math.sin(lat)]]
    selected=[r for r in read_csv(folder/'Fig3_common_epoch_mask.csv') if r['common_success_six_methods']=='True']
    ids={r['epoch_id'] for r in selected}
    if len(selected)!=4153 or len(ids)!=4153 or any(r['identical_final_satellite_sets']!='True' for r in selected):raise ValueError('Invalid phone selection')
    stats={r['model']:r for r in read_csv(folder/'Fig3_statistics.csv')}
    values={m:[] for m in stats};seen={m:set() for m in stats};satellites={};raw_expected={}
    for r in read_csv(folder/'Fig3_common_epoch_errors.csv.gz'):
        model=r['model_name'];epoch=r['epoch_id']
        if epoch not in ids or epoch in seen[model] or r['status']!='SUCCESS' or r['numerical_success']!='1':raise ValueError('Invalid phone solution')
        seen[model].add(epoch);sig=tuple(sorted(r['used_satellites'].split(',')))
        if satellites.setdefault(epoch,sig)!=sig:raise ValueError('Phone satellite sets differ')
        xyz=[float(r[k]) for k in ('x_m','y_m','z_m')];delta=[a-b for a,b in zip(xyz,ref)]
        enu=[sum(a*b for a,b in zip(row,delta)) for row in R];enu[2]-=1.08
        for x,k in zip(enu,['east_m','north_m','up_m']):close(x,r[k])
        close(float(r['height_reduction_m']),1.08)
        for i,k in enumerate(['ground_x_m','ground_y_m','ground_z_m']):close(xyz[i]-R[2][i]*1.08,r[k])
        h=math.hypot(enu[0],enu[1]);d=math.sqrt(sum(x*x for x in enu))
        close(h,r['horizontal_m']);close(d,r['error_3d_m'])
        values[model].append((h,enu[2],d));raw_expected[(epoch,model)]=xyz
    if any(s!=ids for s in seen.values()):raise ValueError('Incomplete phone common set')
    raw_file=next((SAMPLE/'rt_data').rglob('model_results.csv'));matched=set()
    with raw_file.open(encoding='utf-8-sig',newline='') as f:
        for r in csv.DictReader(f):
            k=(r['epoch_id'],r['model_name'])
            if k in raw_expected:
                if k in matched:raise ValueError('Duplicate original real-time row')
                for a,n in zip(raw_expected[k],['x_m','y_m','z_m']):close(a,r[n])
                matched.add(k)
    if len(matched)!=24918:raise ValueError('Original phone coordinates incomplete')
    actual={}
    for m,v in values.items():
        a={'horizontal_rmse_m':rms([x[0] for x in v]),'up_rmse_m':rms([x[1] for x in v]),'error_3d_rmse_m':rms([x[2] for x in v]),'error_3d_p95_m':p95([x[2] for x in v])}
        for k,x in a.items():close(x,stats[m][k])
        actual[m]=a
    for m,a in actual.items():
        for metric,field in [('horizontal_rmse_m','horizontal_improvement_pct'),('up_rmse_m','up_improvement_pct'),('error_3d_rmse_m','3d_improvement_pct')]:close(100*(1-a[metric]/actual['GPSK'][metric]),stats[m][field],1e-7)
    return {'case':'phone','common_epochs':4153,'original_realtime_rows_verified':len(matched),'height_reduction_m':1.08,'statistics':actual}
def verify_tow2(folder):
    target={r['method']:r for r in read_csv(folder/'paper_common_statistics.csv')}
    common={(int(r['gps_week']),float(r['gps_tow'])) for r in read_csv(folder/'common_epochs.csv')}
    series={m:{} for m in METHODS};seen={m:set() for m in METHODS}
    for r in read_csv(folder/'epoch_errors.csv.gz'):
        m=r['model_name'];k=(int(r['gps_week']),float(r['gps_tow']))
        if k in seen[m]:raise ValueError('Duplicate TOW2 row')
        seen[m].add(k)
        if r['successful']=='1' and r['reference_matched']=='1':
            d=math.sqrt(sum(float(r[n])**2 for n in ['east_m','north_m','up_m']));close(d,r['error_3d_m'],2e-9)
            series[m][k]=float(r['error_3d_m'])
    intersection=set.intersection(*(set(s) for s in series.values()))
    if intersection!=common or len(common)!=2832 or any(len(s)!=2880 for s in seen.values()):raise ValueError('Invalid TOW2 epoch set')
    stats={m:p95([s[k] for k in common]) for m,s in series.items()}
    for m,value in stats.items():
        close(value,target[m]['p95_3d_m'],5e-9);close(100*(1-value/stats['GPSK']),target[m]['p95_improvement_vs_gpsk_pct'],1e-7)
    return {'case':'tow2','input_epochs':2880,'common_epochs':2832,'per_epoch_rows':25920,'p95_3d_m':stats}
def verify_hkkt(folder):
    masks=read_csv(folder/'common_epochs.csv');common={(int(r['gps_week']),float(r['gps_tow'])):r for r in masks}
    disturbance={k for k,r in common.items() if r['disturbance']=='True'}
    if len(common)!=720 or len(disturbance)!=180:raise ValueError('Invalid HKKT windows')
    models=['elevation','E_plus_ROTI'];series={m:{} for m in models}
    for r in read_csv(folder/'paired_epoch_errors.csv'):
        k=(int(r['gps_week']),float(r['gps_tow']));m=r['model']
        if k not in common or k in series[m] or r['mask']!=common[k]['used_satellite_mask']:raise ValueError('HKKT pairing mismatch')
        h=math.hypot(float(r['east_m']),float(r['north_m']));close(h,r['horizontal_m'])
        series[m][k]=(h,float(r['up_m']))
    if any(set(s)!=set(common) for s in series.values()):raise ValueError('HKKT results incomplete')
    computed={}
    for row in read_csv(folder/'statistics.csv'):
        keys=set(common) if row['window']=='figure_720_epochs' else disturbance
        index=0 if row['component']=='horizontal' else 1
        values=[abs(series[row['model']][k][index]) for k in keys]
        value=rms(values) if row['metric']=='RMSE' else p95(values) if row['metric']=='P95' else max(values)
        close(value,row['value_m']);computed[(row['window'],row['component'],row['model'],row['metric'])]=value
    actual={}
    for comp,index in [('horizontal',0),('vertical',1)]:
        base=rms([series['elevation'][k][index] for k in disturbance]);roti=rms([series['E_plus_ROTI'][k][index] for k in disturbance])
        actual[comp]={'elevation_rmse_m':base,'E_plus_ROTI_rmse_m':roti,'improvement_pct':100*(1-roti/base)}
    for row in read_csv(folder/'Table2_RMSE.csv'):
        key=(row['window'],row['component'],row['model'],row['metric']);close(computed[key],row['value_m'])
        if row['model']=='E_plus_ROTI':close(actual[row['component']]['improvement_pct'],row['reduction_vs_elevation_pct'],1e-7)
    g30=[];valid_count=0
    for r in read_csv(folder/'roti_samples.csv'):
        if r['valid']!='1':continue
        value=float(r['standard_roti_tecu_min']);close(value,12*float(r['roti_delta_tec_tecu']),1e-9)
        if not 24<=int(r['window_sample_count'])<=60:raise ValueError('Invalid ROTI window count')
        if int(r['satellite'])==30:g30.append(value)
        valid_count+=1
    if not g30 or max(g30)<=4:raise ValueError('G30 disturbance missing')
    return {'case':'hkkt','figure_epochs':720,'disturbance_epochs':180,'table2':actual,'valid_roti_rows':valid_count,'G30_max_roti_tecu_min':max(g30)}
def archived_statistics(case):
    folder=SAMPLE/'outputs'/DIRECTORIES[case]
    return {'phone':verify_phone,'tow2':verify_tow2,'hkkt':verify_hkkt}[case](folder)

def execute(cli, arguments, directory):
    directory.mkdir(parents=True, exist_ok=False)
    cmd = [str(cli)] + list(map(str, arguments))
    record = {'command':cmd,'cwd':str(ROOT),'cli_sha256':digest(cli)}
    with (directory/'run.log').open('w', encoding='utf8') as log:
        done = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
    record['exit_code'] = done.returncode
    (directory/'run_manifest.json').write_text(json.dumps(record,indent=2)+'\n',encoding='utf8')
    if done.returncode: raise RuntimeError('Solver failed; see '+str(directory/'run.log'))

def outputs(directory):
    return ['--output',directory/'positions.csv','--summary',directory/'summary.csv',
            '--errors',directory/'errors.csv','--common-epochs',directory/'common.csv']

def run_hkkt(cli, out):
    d = SAMPLE/'hkkt'
    args = ['post','--obs',d/'hkkt0740.01o','--nav',d/'hkkt0740.01n',
            '--dcb-mode','selected','--dcb',d/'P1C10103.DCB',
            '--model-mask','0x4','--navsys','0x1','--elevation','15',
            '--roti-mode','augment','--roti-config',d/'roti_precise_configuration.native',
            '--roti-meteorology',d/'met.csv','--roti-qc','2',
            '--reference-xyz','-2405143.899,5385195.2549,2420032.544','--reference-up','0.0083']
    for name, profile in [('E_plus_ROTI',4),('elevation',5)]:
        directory = out/name
        execute(cli,args+['--roti-weight',profile,'--roti-directory',directory/'roti']+outputs(directory),directory)

def run_tow2(cli, out):
    d = SAMPLE/'TOW2/2024/260'
    ref = json.loads((SAMPLE/'outputs/TOW2_2024_260/reference.json').read_text(encoding='utf-8-sig'))
    args = ['post','--obs',d/'TOW200AUS_R_20242600000_01D_30S_MO.crx.gz',
            '--nav',d/'BRDC00IGS_R_20242600000_01D_MN.rnx.gz','--cnav',d/'hour2600.24b_cnav',
            '--dcb-mode','selected','--dcb','|'.join(str(d/x) for x in ['P1P22409_ALL.DCB.Z','P1C12409_RINEX.DCB.Z','P2C22409_RINEX.DCB.Z']),
            '--sbas',d/'M1222600.24b.Z','--navsys','0x7d','--elevation','15',
            '--reference-xyz',','.join(map(str,ref['arp_xyz_m']))]
    for name, file, mask in [('IGSG','IGS0OPSFIN_20242600000_01D_02H_GIM.INX.gz','0x3ff'),
                             ('IRTG','irtg2600.24i.Z','0x12'),('UADG','uadg2600.24i.Z','0x12')]:
        directory=out/name
        execute(cli,args+['--ionex',d/file,'--model-mask',mask]+outputs(directory),directory)
    series={m:{} for m in METHODS}
    for product in ['IGSG','IRTG','UADG']:
        for row in read_csv(out/product/'errors.csv'):
            model=row['model_name']
            if product=='IGSG':
                if model=='SBAS':model='SBAS-M122'
                if model not in series or model in ('IRTG','UADG'):continue
            else:
                if model!='GIM':continue
                model=product
            if row['successful']=='1' and row['reference_matched']=='1':
                key=(int(row['gps_week']),round(float(row['gps_tow']),6))
                series[model][key]=float(row['error_3d_m'])
    common=set.intersection(*(set(x) for x in series.values()))
    if not common:raise ValueError('No nine-method common epochs')
    base=p95([series['GPSK'][k] for k in common])
    with (out/'paper_common_statistics.csv').open('w',encoding='utf8',newline='') as f:
        writer=csv.writer(f);writer.writerow(['method','common_epochs','p95_3d_m','p95_improvement_vs_gpsk_pct'])
        for model in METHODS:
            value=p95([series[model][k] for k in common]);writer.writerow([model,len(common),value,100*(base-value)/base])
    with (out/'paper_common_epochs.csv').open('w',encoding='utf8',newline='') as f:
        writer=csv.writer(f);writer.writerow(['gps_week','gps_tow'])
        writer.writerows(sorted(common))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case',choices=['phone','tow2','hkkt','all'],default='all')
    group=parser.add_mutually_exclusive_group()
    group.add_argument('--check-only',action='store_true')
    group.add_argument('--verify-archived',dest='verify_archived',action='store_true',help='Independently recalculate the bundled reference statistics without running the solver.')
    group.add_argument('--verify-v9',dest='verify_archived',action='store_true',help=argparse.SUPPRESS)
    parser.add_argument('--cli',type=Path);parser.add_argument('--output',type=Path)
    args=parser.parse_args();cases=['phone','tow2','hkkt'] if args.case=='all' else [args.case]
    print(json.dumps({'validated_files':{case:validate(case) for case in cases}},indent=2))
    if args.verify_archived:print(json.dumps([archived_statistics(case) for case in cases],indent=2));return
    if args.check_only:return
    if args.case in ('phone','all'):parser.error('Use --verify-archived for recorded phone data; choose tow2 or hkkt for a new solver run.')
    if not args.cli:parser.error('--cli is required for a new solver run')
    cli=args.cli.resolve()
    if not cli.is_file():raise FileNotFoundError(cli)
    stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    out=(args.output or ROOT/'build/paper-reproduction'/f'{args.case}-{stamp}').resolve()
    out.mkdir(parents=True,exist_ok=False)
    (run_tow2 if args.case=='tow2' else run_hkkt)(cli,out)
    print('Results:',out)
if __name__=='__main__':main()
