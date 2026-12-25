// SPDX-License-Identifier: GPL-2.0-only
/* G0345D isolated MDSS power vote and atomic validation. */
#include <linux/dma-mapping.h>
#include <linux/dma-resv.h>
#include <linux/workqueue.h>
#include <linux/interrupt.h>
#include <drm/drm_vblank.h>
#include <drm/drm_atomic.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/interconnect.h>
#include <linux/of_platform.h>
#include <linux/regmap.h>
#include <linux/pm_runtime.h>
#include <linux/delay.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_vblank.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>

#define SIZE1080 ((2160u << 16) | 1080)
#define SPLASH 0x83401000u
struct hand {
 void __iomem *regs;
 struct drm_framebuffer *held,*second,*third;
 struct mutex gate;
 bool owned,stopped,trial_active,edge_ok;
 int line;
 struct completion edge;
 u32 hits,saved_mask,delivered;
 struct delayed_work rescue;
 atomic_t attempted;
 struct drm_device drm;
 struct drm_connector conn;
 struct drm_simple_display_pipe pipe;


};
static const struct drm_display_mode mode = {
 DRM_MODE("1080x2160", DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
  149938,1080,1140,1156,1188,0,2160,2168,2170,2176,0,0)
};
static int modes(struct drm_connector *c)
{
 struct drm_display_mode *m=drm_mode_duplicate(c->dev,&mode);
 if(!m)return 0;
 drm_mode_probed_add(c,m);
 return 1;
}
static const struct drm_connector_helper_funcs helpers={.get_modes=modes};
static const struct drm_connector_funcs conops={
 .reset=drm_atomic_helper_connector_reset,.fill_modes=drm_helper_probe_single_connector_modes,
 .destroy=drm_connector_cleanup,.atomic_duplicate_state=drm_atomic_helper_connector_duplicate_state,
 .atomic_destroy_state=drm_atomic_helper_connector_destroy_state,
};
static int check(struct drm_simple_display_pipe *pipe,struct drm_plane_state *s,
                 struct drm_crtc_state *c)
{

 struct drm_framebuffer *fb=s->fb;
 struct drm_gem_dma_object *obj;
 c->no_vblank=true;
 if(!fb)return 0;
 obj=drm_fb_dma_get_gem_obj(fb,0);
 if(!obj || obj->base.import_attach || obj->dma_addr<0xfd800000ULL ||
    !IS_ALIGNED(obj->dma_addr,PAGE_SIZE) || obj->base.size<4352ULL*2160 ||
    upper_32_bits((u64)obj->dma_addr+obj->base.size-1) ||
    fb->width!=1080 || fb->height!=2160 || fb->pitches[0]!=4352 ||
    fb->offsets[0] || fb->modifier || s->src_x || s->src_y ||
    !drm_mode_equal(&c->mode,&mode))return -EINVAL;
 pr_debug("L069RO candidate id=%u dma=%pad size=%zu stride=%u fmt=%p4cc\n",
  fb->base.id,&obj->dma_addr,obj->base.size,fb->pitches[0],&fb->format->format);
 return 0;
}
static void show(struct drm_simple_display_pipe *,struct drm_crtc_state *,struct drm_plane_state *);
static void hide(struct drm_simple_display_pipe *);
static void flip(struct drm_simple_display_pipe *,struct drm_plane_state *);
static int vb_enable(struct drm_simple_display_pipe *pipe)
{
 struct hand *h=container_of(pipe,struct hand,pipe);
 return READ_ONCE(h->trial_active)?0:-EAGAIN;
}
static void vb_disable(struct drm_simple_display_pipe *pipe) { }
static const struct drm_simple_display_pipe_funcs pops={.enable_vblank=vb_enable,.disable_vblank=vb_disable,.check=check,.enable=show,.disable=hide,.update=flip};
static int guarded_commit(struct drm_device *,struct drm_atomic_commit *,bool);
static void commit_tail(struct drm_atomic_commit *state)
{
 struct drm_device *dev=state->dev;
 drm_atomic_helper_commit_modeset_disables(dev,state);
 drm_atomic_helper_commit_planes(dev,state,0);
 drm_atomic_helper_commit_modeset_enables(dev,state);
 /* Blocking modesets have no userspace event. The helper still installs
  * an internal completion. Finish it after synchronous latch/restore;
  * ordinary nonblocking flips keep their physical IRQ path. */
 struct drm_crtc *crtc;
 struct drm_crtc_state *cs;
 int i;
 for_each_new_crtc_in_state(state,crtc,cs,i) {
  if (drm_atomic_crtc_needs_modeset(cs) && cs->event) {
   unsigned long flags;
   spin_lock_irqsave(&dev->event_lock,flags);
   drm_crtc_send_vblank_event(crtc,cs->event);
   cs->event=NULL;
   spin_unlock_irqrestore(&dev->event_lock,flags);
  }
 }
 drm_atomic_helper_fake_vblank(state);
 drm_atomic_helper_commit_hw_done(state);
 drm_atomic_helper_wait_for_flip_done(dev,state);
 drm_atomic_helper_cleanup_planes(dev,state);
}
static const struct drm_mode_config_helper_funcs tail_ops={.atomic_commit_tail=commit_tail};
static const struct drm_mode_config_funcs cfg={
 .fb_create=drm_gem_fb_create,.atomic_check=drm_atomic_helper_check,.atomic_commit=guarded_commit,
};
DEFINE_DRM_GEM_DMA_FOPS(fops);
static const struct drm_driver drv={
 .driver_features=DRIVER_MODESET|DRIVER_GEM|DRIVER_ATOMIC,
 .name="g0345d",.desc="MDP5 fixed DSI handoff",.major=1,.fops=&fops,
 .dumb_create=drm_gem_dma_dumb_create,
};
/* Read only while runtime PM holds the domain and live MMCC status
 * confirms the parent, MDSS and all required branches. No interrupt ack. */

/* Require the exact kms8 SID 0 route before reading nonsecure CB0. */
static int route_snapshot(char *buf)
{
 void __iomem *g;
 int len;
 u32 id,cr,smr=0,s2=0,n,i,matches=0;
 g=ioremap(0xd00000,0x1000);
 if(!g)return -ENOMEM;
 id=readl(g+0x20);
 cr=readl(g);
 n=id&255;
 if(id && id!=~0U && cr!=~0U && !(cr&BIT(3))){
  if(!(id&BIT(27))){
   s2=readl(g+0xc00);
   matches=1;
  }else if(n && n<=128){
   for(i=0;i<n;i++){
    u32 v=readl(g+0x800+i*4);
    if(!(v&BIT(31)) || (v & ~(v>>16) & 0x7fff))continue;
    smr=v;
    s2=readl(g+0xc00+i*4);
    matches++;
   }
  }
 }
 len=sysfs_emit(buf,"route id0=%08x cr0=%08x matches=%u smr=%08x s2cr=%08x\n",id,cr,matches,smr,s2);
 if(id==0x48014202 && cr==0x00200626 && matches==1 &&
    smr==0x80000000 && s2==0x30000000){
  u32 id1=readl(g+0x24);
  len+=sysfs_emit_at(buf,len,"geometry id1=%08x\n",id1);
  /* 4 KiB pages, 8 pages per half, 1..8 context banks. */
  if((id1>>28)==2 && (id1&255) && (id1&255)<=8){
   void __iomem *gr1=ioremap(0xd01000,4);
   if(gr1){
    u32 bar=readl(gr1);
    iounmap(gr1);
    if(bar!=~0U){
     void __iomem *cb=ioremap(0xd08000,0x60);
     if(cb){
      u32 ctl=readl(cb);
      u32 fsr=readl(cb+0x58);
      iounmap(cb);
      len+=sysfs_emit_at(buf,len,"cb0 cbar=%08x sctlr=%08x fsr=%08x\n",bar,ctl,fsr);
     }
    }
   }
  }
 }
 iounmap(g);
 return len;
}
static ssize_t scan_status_show(struct device *dev,struct device_attribute *attr,char *buf)
{
 static const u32 gates[]={0x2474,0x2308,0x2310,0x231c,0x2314,0x233c,0x2454,0x2458};
 struct device_node *np;
 struct platform_device *cc;
 struct regmap *map;
 struct hand *h=dev_get_drvdata(dev);
 void __iomem *b=h->regs;
 unsigned int v,i;
 int ret=-EAGAIN;
 if(!pm_runtime_active(dev))return -EAGAIN;
 np=of_parse_phandle(dev->of_node,"power-domains",0);
 if(!np)return -ENODEV;
 cc=of_find_device_by_node(np);
 of_node_put(np);
 if(!cc)return -ENODEV;
 map=dev_get_regmap(&cc->dev,NULL);
 if(!map)goto out;
 if(regmap_read(map,0x247c,&v)||!(v&BIT(31)))goto out;
 if(regmap_read(map,0x2304,&v)||!(v&BIT(31))||(v&1))goto out;
 for(i=0;i<ARRAY_SIZE(gates);i++)
  if(regmap_read(map,gates[i],&v)||(v&BIT(31)))goto out;
 if(!strcmp(attr->attr.name,"stream_route")){
  u32 bus,cfg;
  if(regmap_read(map,0x5024,&bus)||regmap_read(map,0x5054,&cfg))goto out;
  if((bus|cfg)&BIT(31)){
   ret=sysfs_emit(buf,"route gated bus=%08x cfg=%08x\n",bus,cfg);
   goto out;
  }
  ret=route_snapshot(buf);
  goto out;
 }
 ret=sysfs_emit(buf,"irq=%08x sel=%x ctl=%x flush=%x timing=%x ufcolor=%06x border=%06x cfg=%08x live=%08x pitch=%u fmt=%x pack=%x status=%x\n",
  readl(b+0x1014),readl(b+0x1004),readl(b+0x2000),readl(b+0x2018),
  readl(b+0x6b800),readl(b+0x6b848),readl(b+0x6b844),readl(b+0x5014),
  readl(b+0x50a4),readl(b+0x5024),readl(b+0x5030),readl(b+0x5034),readl(b+0x5070));
out:
 put_device(&cc->dev);
 return ret;
}
static DEVICE_ATTR_RO(scan_status);
static DEVICE_ATTR(stream_route,0400,scan_status_show,NULL);

#define TEST_PITCH 4352U
#define FRAME_BYTES (TEST_PITCH*2160U)
static int select_frame(void __iomem *b,u32 addr)
{
 u32 v,pitch=addr==SPLASH?3240U:TEST_PITCH;
 u32 fmt=addr==SPLASH?0x2243f:0x236ff;
 u32 pack=addr==SPLASH?0x20001:0x03020001;
 writel(pitch,b+0x5024);
 writel(fmt,b+0x5030);
 writel(pack,b+0x5034);
 writel(addr,b+0x5014);
 writel(BIT(0),b+0x2018);
 if(readl_poll_timeout(b+0x2018,v,!v,250,80000))return -ETIMEDOUT;
 if(readl_poll_timeout(b+0x50a4,v,v==addr,500,80000))return -EIO;
 return readl(b+0x5014)==addr && readl(b+0x5024)==pitch &&
        readl(b+0x5030)==fmt && readl(b+0x5034)==pack?0:-EIO;
}
static irqreturn_t vsync_irq(int line,void *arg)
{
 struct hand *h=arg;
 void __iomem *b=h->regs;
 u32 status;
 disable_irq_nosync(line);
 status=readl(b+0x1014);
 h->edge_ok=!!(status&BIT(27)) && !(status&BIT(26));
 if(status&BIT(27)){
  writel(BIT(27),b+0x1018);
  readl(b+0x1014);
  h->hits++;
 }
 complete(&h->edge);
 return IRQ_HANDLED;
}
static int wait_edge(struct hand *h)
{
 reinit_completion(&h->edge);
 enable_irq(h->line);
 if(!wait_for_completion_timeout(&h->edge,msecs_to_jiffies(75))){
  disable_irq(h->line);
  return -ETIMEDOUT;
 }
 synchronize_irq(h->line);
 return h->edge_ok?0:-EIO;
}
static int prepare_edge(struct hand *h)
{
 void __iomem *b=h->regs;
 int rc;
 if(!h->owned){
  h->saved_mask=readl(b+0x1010);
  if(h->saved_mask)return -EBUSY;
  rc=request_irq(h->line,vsync_irq,IRQF_NO_AUTOEN,"g0345d-flip",h);
  if(rc)return rc;
  h->owned=true;
  writel(BIT(27),b+0x1010);
 }
 if(readl(b+0x1010)!=BIT(27))return -EIO;
 writel(BIT(27),b+0x1018);
 readl(b+0x1014);
 return 0;
}
static void restore(struct hand *h)
{
 int rc;
 h->stopped=true;
 if(h->owned){
  writel(h->saved_mask,h->regs+0x1010);
  pr_info("L069AT23 delivered=%u hits=%u mask=%08x\n",h->delivered,h->hits,readl(h->regs+0x1010));
  free_irq(h->line,h);
  h->owned=false;
 }
 if(!h->held)return;
 rc=select_frame(h->regs,SPLASH);
 msleep(40);
 if(readl(h->regs+0x50a4)!=SPLASH || (readl(h->regs+0x1014)&BIT(26)))rc=-EIO;
 pr_info("L069AT23 restore=%d\n",rc);
 if(!rc){drm_framebuffer_put(h->held);h->held=NULL;
  if(h->third){drm_framebuffer_put(h->third);h->third=NULL;}
  if(h->second){drm_framebuffer_put(h->second);h->second=NULL;}
 }
}
static void rescue(struct work_struct *work)
{
 struct hand *h=container_of(to_delayed_work(work),struct hand,rescue);
 mutex_lock(&h->gate);
 pr_warn("L069AT23 watchdog\n");
 restore(h);
 mutex_unlock(&h->gate);
}
static void hide(struct drm_simple_display_pipe *pipe)
{
 struct hand *h=container_of(pipe,struct hand,pipe);
 cancel_delayed_work_sync(&h->rescue);
 drm_crtc_vblank_off(&pipe->crtc);
 WRITE_ONCE(h->trial_active,false);
 restore(h);
 if(!h->held)atomic_set(&h->attempted,0);
}
static void show(struct drm_simple_display_pipe *pipe,struct drm_crtc_state *c,
                 struct drm_plane_state *p)
{
 struct hand *h=container_of(pipe,struct hand,pipe);
 int rc;
 h->stopped=false;h->hits=0;h->delivered=0;
 WRITE_ONCE(h->trial_active,true);
 drm_crtc_vblank_on(&pipe->crtc);
 drm_framebuffer_get(p->fb);
 h->held=p->fb;
 rc=select_frame(h->regs,(u32)drm_fb_dma_get_gem_obj(p->fb,0)->dma_addr);
 msleep(40);
 if(readl(h->regs+0x1014)&BIT(26))rc=-EIO;
 pr_info("L069AT23 enable fb=%u rc=%d live=%08x\n",p->fb->base.id,rc,readl(h->regs+0x50a4));
 if(rc)restore(h);
 else schedule_delayed_work(&h->rescue,msecs_to_jiffies(60000));
}
static void flip(struct drm_simple_display_pipe *pipe,struct drm_plane_state *old)
{
 struct hand *h=container_of(pipe,struct hand,pipe);
 struct drm_framebuffer *fb=pipe->plane.state->fb;
 void __iomem *b=h->regs;
 u32 v,addr;
 int rc;
 if(!old->fb || !fb || old->fb==fb)return;
 mutex_lock(&h->gate);
 if(h->stopped || !h->held)goto out;
 if(fb!=h->held && fb!=h->second && fb!=h->third){
  if(h->third){restore(h);goto out;}
  drm_framebuffer_get(fb);
  if(!h->second)h->second=fb;else h->third=fb;
 }
 addr=drm_fb_dma_get_gem_obj(fb,0)->dma_addr;
 if(readl(b+0x50a4)!=drm_fb_dma_get_gem_obj(old->fb,0)->dma_addr ||
    readl(b+0x2018) || (readl(b+0x1014)&BIT(26))){restore(h);goto out;}
 if(prepare_edge(h)){restore(h);goto out;}
 writel(addr,b+0x5014);
 writel(BIT(0),b+0x2018);
 rc=readl_poll_timeout(b+0x2018,v,!v,250,80000);
 if(!rc)rc=readl_poll_timeout(b+0x50a4,v,v==addr,500,80000);
 if(!rc){
  rc=drm_crtc_vblank_get(&pipe->crtc);
  if(!rc){
   rc=wait_edge(h);
   if(!rc && !drm_crtc_handle_vblank(&pipe->crtc))rc=-EIO;
   drm_crtc_vblank_put(&pipe->crtc);
  }
 }
 if(readl(b+0x50a4)!=addr)rc=-EIO;
 if(readl(b+0x1014)&BIT(26))rc=-EIO;
 if(rc || h->hits<=2 || !(h->hits%120))pr_info("L069AT23 flip fb=%u rc=%d live=%08x\n",fb->base.id,rc,readl(b+0x50a4));
 if(rc)restore(h);
 else if(pipe->crtc.state->event){
  unsigned long flags;
  spin_lock_irqsave(&h->drm.event_lock,flags);
  drm_crtc_send_vblank_event(&pipe->crtc,pipe->crtc.state->event);
  pipe->crtc.state->event=NULL;
  spin_unlock_irqrestore(&h->drm.event_lock,flags);
  h->delivered++;
 }
out:
 mutex_unlock(&h->gate);
}
static int guarded_commit(struct drm_device *dev,struct drm_atomic_commit *state,bool nonblock)
{
 struct hand *h=container_of(dev,struct hand,drm);
 struct drm_crtc_state *c=drm_atomic_get_new_crtc_state(state,&h->pipe.crtc);
 struct drm_plane_state *p=drm_atomic_get_new_plane_state(state,&h->pipe.plane);
 struct drm_gem_dma_object *obj;
 char *page;
 int ret=-EAGAIN;
 if(!c || ((nonblock || c->event) && (!c->active || drm_atomic_crtc_needs_modeset(c))))return -EOPNOTSUPP;
 if(!c->active){
  if(c->enable || (p && p->fb))return -EINVAL;
  return drm_atomic_helper_commit(dev,state,false);
 }
 if(!c->enable || !p || !p->fb || p->crtc!=&h->pipe.crtc ||
    p->fb->format->format!=DRM_FORMAT_XRGB8888 || check(&h->pipe,p,c))return -EINVAL;
 obj=drm_fb_dma_get_gem_obj(p->fb,0);
 if(obj->base.size<4352ULL*2160)return -ERANGE;
 if(!drm_atomic_crtc_needs_modeset(c)){
  struct drm_plane_state *prior=drm_atomic_get_old_plane_state(state,&h->pipe.plane);
  if(!prior || !prior->fb || !prior->crtc || !atomic_read(&h->attempted) || h->stopped)return -EINVAL;
  if(!nonblock || !c->event || prior->fb==p->fb)return -EINVAL;
  if(!dma_resv_test_signaled(obj->base.resv,DMA_RESV_USAGE_WRITE))return -EBUSY;
  return drm_atomic_helper_commit(dev,state,true);
 }
 if(atomic_read(&h->attempted))return -EBUSY;
 if(dma_resv_wait_timeout(obj->base.resv,DMA_RESV_USAGE_WRITE,false,
                          msecs_to_jiffies(1500))<=0)return -ETIMEDOUT;
 page=(char *)get_zeroed_page(GFP_KERNEL);
 if(!page)return -ENOMEM;
 if(scan_status_show(dev->dev,&dev_attr_stream_route,page)<=0 ||
    !strstr(page,"cb0 cbar=00000000 sctlr=000f0080 fsr=00000400\n"))goto done;
 if(scan_status_show(dev->dev,&dev_attr_scan_status,page)<=0 ||
    strcmp(page,"irq=08000100 sel=100 ctl=1 flush=0 timing=1 ufcolor=0000ff border=000000 cfg=83401000 live=83401000 pitch=3240 fmt=2243f pack=20001 status=0\n"))goto done;
 if(atomic_xchg(&h->attempted,1)){ret=-EBUSY;goto done;}
 ret=drm_atomic_helper_commit(dev,state,false);
 if(ret)atomic_set(&h->attempted,0);
done:
 free_page((unsigned long)page);
 return ret;
}
static struct attribute *scan_attrs[]={&dev_attr_scan_status.attr,&dev_attr_stream_route.attr,NULL};
static const struct attribute_group scan_group={.attrs=scan_attrs};
static int probe(struct platform_device *pdev)
{
 static const char * const names[]={"mdp0-mem","mdp1-mem"};
 int i;
 static const u32 formats[]={DRM_FORMAT_XRGB8888};
 struct device *dev=&pdev->dev;
 struct hand *h;
 struct drm_device *drm;
 int ret;
 if(!of_machine_is_compatible("gree,g0345d"))return -ENODEV;
 ret=dma_set_mask_and_coherent(dev,DMA_BIT_MASK(32));
 if(ret)return ret;
 h=devm_drm_dev_alloc(dev,&drv,struct hand,drm);
 if(IS_ERR(h))return PTR_ERR(h);
 h->line=platform_get_irq(pdev,0);
 if(h->line<0)return h->line;
 init_completion(&h->edge);
 mutex_init(&h->gate);
 INIT_DELAYED_WORK(&h->rescue,rescue);
 drm=&h->drm;
 /* The platform bus attaches and powers up the DT domain before probe.
  * Hold it for this diagnostic boot. Do not access any display registers.
  */
 if(!dev->pm_domain)return -ENODEV;
 ret=devm_pm_runtime_get_noresume(dev);
 if(ret)return ret;
 ret=devm_pm_runtime_set_active_enabled(dev);
 if(ret)return ret;
 for(i=0;i<ARRAY_SIZE(names);i++){
  struct icc_path *path=devm_of_icc_get(dev,names[i]);
  if(IS_ERR_OR_NULL(path))return dev_err_probe(dev,path?PTR_ERR(path):-ENODEV,"missing %s\n",names[i]);
  ret=icc_set_bw(path,0,MBps_to_icc(6400));
  if(ret)return dev_err_probe(dev,ret,"vote %s\n",names[i]);
  dev_info(dev,"L069BW %s peak=6400 MB/s accepted\n",names[i]);
 }
 h->regs=devm_platform_ioremap_resource(pdev,0);
 if(IS_ERR(h->regs))return PTR_ERR(h->regs);
 ret=drmm_mode_config_init(drm);
 if(ret)return ret;
 drm->mode_config.funcs=&cfg;
 drm->mode_config.helper_private=&tail_ops;
 drm->mode_config.min_width=drm->mode_config.max_width=1080;
 drm->mode_config.min_height=drm->mode_config.max_height=2160;
 drm_connector_helper_add(&h->conn,&helpers);
 ret=drm_connector_init(drm,&h->conn,&conops,DRM_MODE_CONNECTOR_DSI);
 if(ret)return ret;
 ret=drm_simple_display_pipe_init(drm,&h->pipe,&pops,formats,1,NULL,&h->conn);
 if(ret)return ret;

 ret=drm_vblank_init(drm,1);
 if(ret)return ret;
 drm_mode_config_reset(drm);
 platform_set_drvdata(pdev,h);
 ret=devm_device_add_group(dev,&scan_group);
 if(ret)return ret;
 return drm_dev_register(drm,0);
}
static void shutdown(struct platform_device *p)
{
 struct hand *h=platform_get_drvdata(p);
 if(h)drm_atomic_helper_shutdown(&h->drm);
}
static const struct of_device_id ids[]={{.compatible="gree,g0345d-mdp5-handoff"},{}};
static struct platform_driver handoff_driver={
 .probe=probe,.shutdown=shutdown,
 .driver={.name="g0345d-kms",.of_match_table=ids,.suppress_bind_attrs=true},
};
builtin_platform_driver(handoff_driver);
