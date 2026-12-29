import sys,pathlib,math,cmath,statistics as st
folder=pathlib.Path(__file__).resolve().parent/'measurements'
files=['scan15','back15','forward19','reverse19']
def read(name):
 samples=[]
 for line in (folder/(name+'.txt')).read_text().splitlines():
  if line.startswith('SCAN '):
   i,*xs=map(int,line.split()[1:]); assert i==len(samples)
   samples+=xs
 assert len(samples)==513
 return samples
def analysis(x,s):
 y=[x[0]]
 for v in x[1:]:
  y.append(y[-1]+(v-y[-1]+8192)%16384-8192)
 ref=[s*i*64 for i in range(len(x))]
 off=st.mean(u-v for u,v in zip(y[:-1],ref[:-1]))
 exp=[v+off for v in ref]
 err=[u-v for u,v in zip(y[:-1],exp)]
 coefs=[2*sum(z*cmath.exp(-2j*math.pi*n*t/16384) for t,z in zip(exp,err))/len(err) for n in range(1,65)]
 return coefs,err,exp,y
def turns(name,sign):
 xs=read(name)
 for j in (0,256):
  chunk=xs[j:j+257]
  assert all(0<=x<16384 for x in chunk)
  assert abs(analysis(chunk,sign)[3][-1]-chunk[0]-sign*16384)<256
  yield chunk

# Fit only the slow bidirectional runs. The field is a proxy, not a shaft reference.
coeffs=[analysis(x,(-1)**i)[0][0] for i,n in enumerate(files[:2]) for x in turns(n,(-1)**i)]
c=sum(coeffs)/len(coeffs)
lut=[round(-256*(c*cmath.exp(2j*math.pi*i/64)).real) for i in range(64)]
table=''.join('    '+', '.join(map(str,lut[i:i+8]))+',\n' for i in range(0,64,8))
path=folder.parent.parent/'src/encoder_table.inc'
if '--generate' in sys.argv:
 path.write_text(table)
assert path.read_text()==table
def fix(x):
 i,r=divmod(x,256)
 return x*256+(lut[i%64]*(256-r)+lut[(i+1)%64]*r)//256
assert all(254<=fix(i+1)-fix(i)<=258 for i in range(16384))
assert fix(16384)-fix(0)==16384*256
print('run,turn,h1_deg,h1_fixed_deg,h16_deg,rms_deg,rms_fixed_deg')
for i,n in enumerate(files+['validation_fwd','validation_rev']):
 s=(-1)**i
 for j,x in enumerate(turns(n,s)):
  a,e,*_=analysis(x,s)
  b,f,*_=analysis([(fix(v)/256)%16384 for v in x],s)
  print(n,j+1,*[round(v*360/16384,4) for v in (abs(a[0]),abs(b[0]),abs(a[15]),st.pstdev(e),st.pstdev(f))],sep=',')
