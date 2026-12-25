#include "visual_budget.hpp"
#include "visual_evidence.hpp"
#include <stdexcept>
#include <iostream>
using namespace raviro;
namespace {
void check(bool ok,const char *message){if(!ok)throw std::runtime_error(message);}
void evidence(){
  VisualEvidence e;
  e.admit(1,1.,1.);e.admit(1,1.01,1.01);e.admit(2,1.02,1.02);
  e.admit(3,1.03,1.03);e.admit(4,1.04,1.04);
  check(e.qualified(1.04)<0,"duplicate id is not evidence");
  e.admit(5,.5,1.04);e.admit(6,2.,1.04);
  check(e.qualified(1.04)<0,"old/future evidence rejected");
  e.admit(5,1.06,1.07);
  check(e.qualified(1.07)==1.06,"five real distinct accepted observations in rolling window");
  check(e.qualified(1.10)==1.06,"no fictitious refresh when time advances");
  check(e.qualified(1.18)<0,"window expires even if measurements once qualified");
  for(int i=0;i<2000;i++)e.admit(i,2.,2.);
  check(e.latest.size()==VisualEvidence::capacity,"bounded evidence memory");
}
void budget(){
  VisualBudget b;
  constexpr int64_t ms=1000000, nominal=90*ms;
  check(!b.coalesce(0,true),"first due stereo protected");
  b.observe(0,true,false,45.);
  check(b.coalesce(33*ms,true),"non-due old pair can coalesce");
  check(!b.coalesce(66*ms,true),"due old pair protected");
  b.observe(15*ms,false,true,20.);
  check(!b.allowDown(105*ms,nominal,true,false,true,true),"protect pending front under lag");
  check(b.allowDown(170*ms,nominal,true,false,false,true),"unhealthy front still permits down recovery");
  check(b.allowDown(220*ms,nominal,true,false,true,true),"healthy front cannot starve down indefinitely");
  check(b.downPeriod(300*ms,nominal,false)==nominal,"front absent permits nominal rate");
  check(b.allowDown(300*ms,nominal,false,false,false,false),"down-only fallback permitted");
  b.reset();
  check(b.last_front<0 && b.last_down<0,"reset clears epoch");
  // Fixed ready timestamps, deterministic backlog and servicing costs.
  // This unit policy model is not a ROS/CPU/queue latency benchmark.
  int front=0,down=0;
  for(int k=0;k<300;k++){
    int64_t stamp=k*33333333LL;
    if(!b.coalesce(stamp,true)){b.observe(stamp,true,false,45.);front++;}
    if(b.allowDown(stamp+10*ms,nominal,true,false,true,true)){
      b.observe(stamp+10*ms,false,true,20.);down++;
    }
  }
  check(front>=145 && front<=155,"front reservation cadence");
  check(down>=40 && down<=115,"bounded down cadence under simulated contention");
  std::cout<<"policy model (10s): front="<<front<<" down="<<down<<"\n";
}
}
int main(){try{evidence();budget();std::cout<<"P26R policy and evidence PASS\n";}
catch(const std::exception &e){std::cerr<<e.what()<<"\n";return 1;}}
