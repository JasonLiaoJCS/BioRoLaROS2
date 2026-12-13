"""Exercise the production CSV queue without a ROS graph or device."""
from pathlib import Path
import subprocess


def test_queue_overload_drain_and_reuse(tmp_path):
    src=Path(__file__).resolve().parents[1]/'src'
    binary=tmp_path/'test_writer'
    subprocess.run(['c++','-std=c++17','-pthread','-I',str(src),'-x','c++','-','-o',str(binary)],
                   text=True,check=True,timeout=60,input=r"""
#include "csv_writer.hpp"
#include <cassert>
using recorder::CsvWriter;

int main() {
    CsvWriter w;
    assert(!w.active() && w.rows(w.summary)==0);
    std::filesystem::create_directory("first");
    w.open("first");
    w.append(w.motor,"saved\n");
    w.append(w.motor,std::string(w.byte_limit+1,'x'));
    w.append(w.motor,"refused\n");
    w.close();
    assert(std::string(w.error())=="csv_queue_full" && w.pending()==0);
    assert(w.rows(w.motor)==1 && std::filesystem::file_size("first/motor_samples.csv")==6);
    std::filesystem::create_directory("second");
    w.open("second");
    assert(!w.error() && w.rows(w.motor)==0);
    w.append(w.transport,"header\n",0);
    w.append(w.transport,"a\nb\n",2);
    w.sync();
    assert(w.rows(w.transport)==2 && w.pending()==0);
    for(int i=0;i<4000;++i) w.append(w.summary,std::to_string(i)+"\n");
    w.close();
    assert(!w.error() && w.pending()==0 && w.rows(w.summary)==4000);
    std::ifstream f("second/summary.csv");
    for(int i=0;i<4000;++i) {int n; assert((f>>n) && n==i);}
}
""")
    subprocess.run([str(binary)],cwd=tmp_path,check=True,timeout=10)
