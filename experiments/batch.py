import argparse
from concurrent.futures import ProcessPoolExecutor
from src.evaluation import *


def main():
    p=argparse.ArgumentParser()
    p.add_argument('label',help='dev 使用开发集，其他名称使用固定测试集，禁止覆盖')
    p.add_argument('--workers',type=int,default=3)
    args=p.parse_args()
    if not args.label.isidentifier():
        p.error('使用简单目录名')
    dev=args.label=='dev' or args.label.startswith('dev_')
    path=ROOT/'results'/args.label
    path.mkdir(exist_ok=False)
    (path/'freeze.json').write_text(json.dumps(lock(),indent=2))
    jobs=list(cases(dev))
    rows=[]
    with ProcessPoolExecutor(args.workers) as pool, open(path/'trials.csv','w',newline='') as f:
        for row in pool.map(trial,jobs,chunksize=4):
            if not rows:
                writer=csv.DictWriter(f,fieldnames=row)
                writer.writeheader()
            writer.writerow(row)
            f.flush()
            rows.append(row)
    save(path/'summary.csv',aggregate(rows))
    save(path/'ablation.csv',ablate(dev))
    assert lock()==json.loads((path/'freeze.json').read_text())
    print((path/'summary.csv').read_text())

if __name__=='__main__':
    main()
