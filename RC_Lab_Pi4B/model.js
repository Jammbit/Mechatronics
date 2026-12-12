// Open-frame RC car. Dimensions are illustrative, in metres.
const black=0x191f28,rubber=0x252a32,graphite=0x394656,silver=0xb7c7d1,steel=0x788b98,
      white=0xeaf0ee,orange=0xff6221,amber=0xffae30,blue=0x2076c4,teal=0x0ec4bb,gold=0xe1af55;
const chassis=new Mesh(),wheel=new Mesh(),deck=new Mesh(),scanner=new Mesh(),cameraBoard=new Mesh(),
      pack=new Mesh(),drive=new Mesh(),servo=new Mesh(),horn=new Mesh(),lower=new Mesh(),lidarBase=new Mesh();
function screw(m,x,y,z,r=.003){
 m.cyl([x,y,z],[x,y,z+.002],r,silver,8,.55);
 m.box([x,y,z+.0021],[r*1.35,r*.28,.0004],black);
}
function wheelModel(m){
 const axle=(y0,y1,r,c,n=28,g=.3)=>m.cyl([0,y0,0],[0,y1,0],r,c,n,g);
 axle(-.019,.019,.050,rubber,36,.025);
 for(let h of [-1,1]){
  m.ring([0,.018*h,0],Y,.040,.008,0x20242b,36,8,.035);
  axle(.02*h,.026*h,.034,black,32);
  m.ring([0,.026*h,0],Y,.031,.0026,steel,32,6,.62);
  m.ring([0,.0262*h,0],Y,.0288,.0012,orange,32,5,.4);
  for(let j=0;j<8;j++){
   let a=j*PI/4;
   m.box([.019*cos(a),.027*h,.019*sin(a)],[.023,.0038,.0054],0x7a8a96,.55,ry(-a+.21));
  }
  axle(.026*h,.030*h,.011,graphite,14);
  axle(.030*h,.032*h,.006,silver,6,.75);
  axle(.032*h,.033*h,.003,black,8);
 }
 for(let j=0;j<28;j++){
  for(let h of [-1,1]){
   const a=(j+(h>0?.32:0))*TAU/28;
   m.box([.051*cos(a),.012*h,.051*sin(a)],[.006,.023,.0073],0x30343a,.05,join(ry(-a),rx(.32*h)));
  }
 }
}
function suspension(m){
 for(const [x,dir] of [[0,1],[WB,-1]]){
  m.box([x,0,.056],[.035,.11,.021],graphite,.33);
  m.box([x,0,.101],[.012,.10,.016],orange,.32);
  for(let sign of [-1,1]){
   const hub=[x,sign*.104,.046],cap=[x,sign*.041,.105],base=[x,sign*.09,.042];
   for(let d of [-1,1])m.cyl([x+d*.039,sign*.032,.038],hub,.0048,black,8);
   m.cyl([x,sign*.024,.055],[x,sign*.106,.055],.0033,silver,8,.55);
   m.cyl([x+dir*.012,sign*.03,.074],[x,sign*.099,.068],.0035,steel,8);
   m.cyl([x,sign*.024,.049],cap,.0058,graphite,8);
   m.cyl(cap,base,.004,silver,10,.64);
   m.cyl(cap,add(cap,mul(sub(base,cap),.60)),.0075,black,12);
   const f=facing(cap,base),wire=[];
   for(let i=0;i<=63;i++){
    let a=i*TAU/9;
    wire.push(apply(f,[.009*cos(a),.009*sin(a),.007+i*.00094]));
   }
   m.cable(wire,.0016,amber,5);
   for(let t of [.04,.88])m.cyl(add(cap,mul(sub(base,cap),t)),add(cap,mul(sub(base,cap),t+.075)),.011,graphite,12,.5);
   screw(m,x,sign*.041,.109);
   m.cyl([x,sign*.087,.053],[x,sign*.099,.053],.016,graphite,12);
  }
 }
}
function buildCar(){
 wheelModel(wheel);suspension(lower);
 const m=chassis;
 m.box([.134,0,.036],[.385,.125,.009],0x2a343e,.28);
 m.box([.134,0,.043],[.206,.170,.009],graphite,.3);
 for(const h of [-1,1]){
  m.box([.134,h*.085,.047],[.209,.007,.016],orange,.25);
  for(let j=0;j<6;j++)screw(m,.046+j*.035,.082*h,.055,.0024);
  m.box([.135,h*.065,.063],[.192,.005,.005],steel,.57);
  for(let x of [.057,.208]){
   m.cyl([x,h*.059,.044],[x,h*.059,.123],.0045,0xe56126,8,.34);
   m.cyl([x,h*.059,.108],[x,h*.059,.122],.006,black,8);
   m.cyl([x,h*.059,.047],[x,h*.059,.057],.006,black,8);
   screw(deck,x,h*.059,.129);
  }
 }
 for(let [x,h] of [[-.062,-1],[.33,1]]){
  m.box([x,0,.044],[.021,.161,.026],black,.08);
  m.box([x+.011*h,0,.046],[.004,.133,.012],orange,.15);
  for(let k of [-1,1]){
   m.box([x+.013*h,.052*k,.049],[.0045,.019,.009],h>0?0xe2ffff:0xf4472b,.27);
   m.box([x-h*.011,.078*k,.044],[.042,.014,.024],black,.21,rz(-h*k*.44));
   screw(m,x,.066*k,.057);
  }
 }
 // Rear differential, brushed-metal motor can, case fins, power leads and ESC.
 drive.cyl([-.021,0,.057],[.026,0,.057],.023,graphite,16,.46);
 for(let j=0;j<5;j++)drive.cyl([-.016+j*.008,0,.057],[-.013+j*.008,0,.057],.0255,black,16);
 drive.cyl([.025,0,.061],[.125,0,.061],.005,silver,10,.6);
 drive.cyl([.041,.001,.071],[.114,.001,.071],.021,0xed6623,24,.5);
 for(let j=0;j<9;j++)drive.cyl([.045+j*.007,.001,.071],[.049+j*.007,.001,.071],.0225,0x303d4d,20,.45);
 for(let x of [.041,.109])drive.cyl([x,0,.071],[x+.006,0,.071],.023,orange,20,.54);
 drive.box([.081,.049,.064],[.05,.044,.033],black);
 for(let i=0;i<8;i++)drive.box([.06+i*.006,.049,.084],[.003,.039,.012],0x388cb9,.48);
 for(let i=0;i<3;i++)drive.cable([[.113,-.009+i*.008,.072],[.127,-.009+i*.008,.086],[.12,.03+i*.006,.095],[.106,.032+i*.006,.075]],.0028,[blue,amber,black][i]);
 pack.box([.133,-.048,.068],[.132,.046,.036],orange,.17);
 pack.box([.133,-.048,.087],[.11,.041,.003],0x202a35);
 for(let i=0;i<2;i++){
  pack.box([.092+.079*i,-.048,.068],[.013,.049,.045],0x242935);
  pack.box([.092+.079*i,-.048,.091],[.011,.033,.003],graphite);
 }
 for(let j=0;j<4;j++)pack.box([.122+j*.008,-.048,.089],[.004,.015,.001],j===3?0x71808e:amber);
 for(let h of [0,1])pack.cable([[.068,-.048+.013*h,.077],[.044,-.045+.012*h,.08],[.044,-.028+.009*h,.106],[.069,.013+.009*h,.106],[.073,.031+.009*h,.075]],.0029,h?0xe84431:black);
 // Inverted steering servo, output horn and camera bracket.
 servo.box([.227,0,.077],[.034,.054,.046],black,.19);
 servo.box([.227,0,.064],[.039,.068,.006],steel,.6);
 servo.box([.227,0,.098],[.036,.055,.011],graphite);
 servo.box([.227,0,.104],[.029,.041,.002],0x1b2229);
 servo.box([.227,0,.105],[.02,.024,.001],0xb48538);
 for(let h of [-1,1])screw(servo,.227,.03*h,.067);
 servo.cyl([.244,0,.061],[.244,0,.077],.009,gold,12,.62);
 horn.box([0,0,0],[.011,.059,.004],silver,.65);
 horn.cyl([0,0,-.003],[0,0,.005],.008,gold,10,.5);
 for(let h of [-1,1])screw(horn,0,.025*h,.002);
 // Electronics shelf and processor.
 deck.box([.133,0,.125],[.177,.133,.007],0x354351,.28);
 for(let h of [-1,1])deck.box([.133,h*.065,.127],[.174,.003,.007],orange,.35);
 deck.box([.091,.005,.133],[.086,.057,.003],0x198355,.1);
 for(let x of [.054,.124])for(let y of [-.019,.029])screw(deck,x,y,.134,.002);
 for(let j=0;j<2;j++){
  deck.box([.052,-.009+j*.022,.143],[.018,.016,.015],silver,.45);
  deck.box([.0429,-.009+j*.022,.143],[.001,.013,.012],j?blue:black);
 }
 deck.box([.088,.002,.137],[.022,.022,.007],steel,.5);
 for(let j=0;j<7;j++)deck.box([.079+j*.003,.002,.143],[.0018,.022,.009],silver,.48);
 deck.box([.113,-.002,.137],[.013,.019,.005],black);
 deck.box([.096,.027,.137],[.053,.006,.006],black);
 for(let i=0;i<18;i++)deck.box([.072+i*.0027,.027,.141],[.0012,.003,.006],gold,.67);
 deck.box([.099,-.043,.132],[.025,.021,.004],blue);
 deck.box([.099,-.043,.136],[.01,.01,.005],black);
 deck.cable([[.106,-.043,.135],[.12,-.043,.143],[.131,-.032,.143],[.125,-.015,.135]],.002,amber);
 for(let j=0;j<3;j++)deck.box([.066+j*.006,-.04,.131],[.003,.005,.003],j?0x64fb9b:orange);
 // Magnetic encoder at left rear, wired into the electronics stack.
 drive.box([0,.086,.061],[.019,.004,.02],0x238c72);
 drive.cyl([0,.083,.056],[0,.089,.056],.005,black,9);
 drive.cable([[0,.086,.07],[.017,.081,.08],[.032,.065,.103],[.058,.045,.116]],.0017,blue);
 // X2-like sensor with visible spinning top and aperture.
 for(let h of [-1,1]){
   lidarBase.cyl([.162,.026*h,.128],[.162,.026*h,.155],.0038,steel,8);
   lidarBase.cyl([.214,.026*h,.128],[.214,.026*h,.155],.0038,steel,8);
 }
  // X2 envelope. The scanner centre defines the measured forward offset.
  lidarBase.box([LIDAR,0,.156],[.062,.061,.002],0x142d40);
  lidarBase.box([LIDAR+.040,0,.156],[.016,.034,.002],black);
  lidarBase.cyl([LIDAR+.048,0,.155],[LIDAR+.048,0,.157],.017,black,22);
  lidarBase.cyl([LIDAR+.048,0,.157],[LIDAR+.048,0,.178],.014,steel,22);
  lidarBase.cyl([LIDAR+.048,0,.178],[LIDAR+.048,0,.184],.005,graphite,16);
  lidarBase.cyl([LIDAR,0,.157],[LIDAR,0,.178],.024,graphite,30);
  lidarBase.cyl([LIDAR,0,.178],[LIDAR,0,.182],.027,0x14599c,32);
  for(const sign of [-1,1])lidarBase.cyl([LIDAR+.01,sign*.025,.180],[LIDAR+.05,sign*.005,.180],.0013,black,6);
  scanner.cyl([0,0,.182],[0,0,.190],.03025,0x1c86d3,32,.48);
  scanner.cyl([0,0,.190],[0,0,.203],.03025,0x101923,32,.38);
  scanner.cyl([0,0,.203],[0,0,.2053],.03025,0x1c86d3,32,.48);
  scanner.box([.018,0,.2053],[.014,.003,.0003],white);
  for(const sign of [-1,1]){
   scanner.box([.028,sign*.010,laserZ],[.004,.011,.012],0x0a1017);
   scanner.cyl([.029,sign*.010,laserZ],[.0301,sign*.010,laserZ],.0044,sign<0?0xa54236:0x407b96,12,.55);
  }
 // Forward camera and flat ribbon.
 cameraBoard.box([.295,0,.091],[.009,.018,.097],graphite);
 cameraBoard.box([.302,0,.137],[.005,.052,.043],0x168162);
 cameraBoard.box([.307,0,.137],[.012,.032,.032],black);
 for(let y of [-.021,.021])for(let z of [.121,.153])cameraBoard.cyl([.304,y,z],[.308,y,z],.0025,gold,8);
 for(let [x,r,c] of [[.312,.017,graphite],[.317,.016,black],[.322,.017,steel],[.324,.015,black],[.326,.011,0x1b4471],[.327,.006,0x09131f]])
  cameraBoard.cyl([x,0,.137],[x+.003,0,.137],r,c,24,.48);
 cameraBoard.cyl([.328,-.005,.142],[.33,-.005,.142],.002,0x83d6ff,8,.9);
 for(let j=0;j<3;j++)cameraBoard.cable([[.295,.015+j*.003,.133],[.258,.014+j*.003,.117],[.231,.014+j*.003,.132],[.205,.019+j*.003,.131]],.0016,j===0?blue:white,5);
}
buildCar();

