"""Recreate the two tables and Figure 3 of the four-page group review."""
from pathlib import Path
import argparse, subprocess, sys
from reproduce import ROOT, rows, write, check

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=ROOT/'derived')
    parser.add_argument('--archive', type=Path)
    args=parser.parse_args()
    out=args.out.resolve()
    flags=['--out',str(out)]
    if args.archive:
        flags+=['--archive',str(args.archive.resolve())]
    def run(script,*opts):
        subprocess.run([sys.executable,str(ROOT/'tools'/script),*opts],check=True)
    run('reproduce.py',*flags)
    run('inspect_inventory.py',str(ROOT),*flags)
    followup={(r['run_id'],r['nav_token']):r for r in rows(out/'interruptions.csv')}
    table=[]
    for r in rows(out/'switches.csv'):
        sign=followup.pop((r['run_id'],r['first_token']),None)
        check(bool(sign)==(r['interruption']=='CANDIDATE'),r['run_id'])
        if sign: check(sign['board']=='loop_sign_electric_05',sign)
        else: check(r['first_success_attempt']=='1',r)
        table.append(dict(run_id=r['run_id'],request_elapsed_s=r['request_elapsed_s'],
                     old_gain_m2=r['old_gain_m2'],new_gain_m2=r['new_gain_m2'],
                     local_gain_m2=r['first_local_gain_m2'],first_drive='E05 sighted' if sign else 'Arrived',
                     arrival_attempt=r['first_success_attempt'] or 'Unreached',
                     e05_final_error_cm=sign['final_error_cm'] if sign else ''))
    check(len(table)==5 and not followup,'unmatched switch records')
    write(out/'table2.csv',table)
    from report_checks import check_report
    check_report(out, args.archive or ROOT/"evidence/formal.zip")
    from wu_check import saved
    saved(out/'wu_summary.json')
    from refit_d12 import main as refit
    refit(out/'d12_refit.csv')
    run('plot_boards.py',str(out))
    print('Wrote table1.csv, table2.csv and figure3.png in',out)
if __name__=='__main__':main()
