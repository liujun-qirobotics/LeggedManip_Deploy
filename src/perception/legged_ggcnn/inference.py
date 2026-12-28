"""GG-CNN Cornell state dict and YOLO26 segmentation. No robot commands."""
import io
import math
import zipfile

import cv2
import numpy as np
import torch
from torch.nn import functional as F
from ultralytics import YOLO



def local_surface(depth, mask, u, v, k):
    """Back-project the chosen pixel using only measured target depths."""
    window = np.s_[max(0,v-2):v+3, max(0,u-2):u+3]
    z = depth[window]
    values = z[(mask[window] > 0) & np.isfinite(z) & (z >= .175) & (z <= 1.5)]
    if values.size < 5:
        return None
    distance = float(np.median(values))
    return [float((u-k[2])*distance/k[0]), float((v-k[5])*distance/k[4]), distance]


def blue_can_caps(rgb, depth, k):
    """Use blue pixels to find the metal lid of the upright 96 mm scene can."""
    blue = cv2.inRange(cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV), (90,90,35), (128,255,255))
    blue[~np.isfinite(depth) | (depth < .175) | (depth > .90)] = 0
    _, _, stats, _ = cv2.connectedComponentsWithStats(cv2.dilate(blue, np.ones((9,9),'uint8')))
    for x,y,w,h,area in stats[1:]:
        if area < 200:
            continue
        region = np.s_[y:y+h,x:x+w]
        side = depth[region][blue[region]>0]
        if len(side) < 60:
            continue
        near = np.percentile(side, 5)
        slab = ((depth > near-.035) & (depth < near+.046)).astype('uint8')
        # Separate the nearly planar lid from the steep side and background.
        delta = cv2.morphologyEx(depth, cv2.MORPH_GRADIENT, np.ones((5,5),'uint8'))
        slab[delta>max(.0055, .009*near)] = 0
        slab = cv2.morphologyEx(slab, cv2.MORPH_CLOSE,np.ones((9,9),'uint8'))
        contours, _ = cv2.findContours(slab,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            (u,v),r = cv2.minEnclosingCircle(contour)
            if (not .017 <= r*near/k[0] <= .030 or cv2.contourArea(contour) < .60*math.pi*r*r
                    or math.hypot(u-x-w/2,v-y-h/2) > r*1.9):
                continue
            mask = np.zeros_like(slab)
            cv2.circle(mask,(round(u),round(v)),round(r)+2,1,-1)
            yield mask


def distant_blue_masks(rgb, depth, k):
    # At shallow angles the lid may be hidden. Locate the blue body instead.
    blue = cv2.inRange(cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV), (90,90,35), (128,255,255))
    blue[~np.isfinite(depth) | (depth < .25) | (depth > 1.6)] = 0
    count, labels, stats, _ = cv2.connectedComponentsWithStats(
        cv2.morphologyEx(blue, cv2.MORPH_CLOSE, np.ones((5,5),'uint8')))
    for i in range(1, count):
        _, _, w, h, area = stats[i]
        if area < 45:
            continue
        mask = (labels == i) & (blue > 0)
        scale = np.median(depth[mask])/k[0]
        if .025 <= w*scale <= .085 and .025 <= h*scale <= .14:
            yield mask.astype('uint8')


class Detector:
    def __init__(self, weights, label, device):
        self.grasp_confidence = .20
        self.roll_limit = math.pi/2
        self.device = device
        self.seg = YOLO(str(weights/'yolo26n-seg.pt'))
        self.select(label)
        with zipfile.ZipFile(weights/'ggcnn_weights_cornell.zip') as z:
            raw = z.read('ggcnn_weights_cornell/ggcnn_epoch_23_cornell_statedict.pt')
        self.params = torch.load(io.BytesIO(raw), weights_only=True, map_location=device)

    def select(self, label):
        if label is None:
            self.label = self.cls = None
            return
        if label == 'blue_can':
            self.label, self.cls = label, None
            return
        cls = next((i for i, name in self.seg.names.items() if name == label), None)
        if cls is None:
            raise ValueError(f'Unknown YOLO class {label!r}')
        self.label, self.cls = label, cls

    def network(self, depth):
        # dougsm/ggcnn v0.1 Cornell: 300x300 mean-centred metres.
        x = torch.from_numpy(depth).to(self.device)[None, None]
        x = (x-x.mean()).clamp(-1, 1)

        def args(name):
            return self.params[name+'.weight'], self.params[name+'.bias']

        for i, (stride, pad) in enumerate(((3, 3), (2, 2), (2, 1)), 1):
            x = F.relu(F.conv2d(x, *args(f'conv{i}'), stride, pad))
        for i, (stride, pad) in enumerate(((2, 1), (2, 2), (3, 3)), 1):
            x = F.relu(F.conv_transpose2d(x, *args(f'convt{i}'), stride, pad, 1))
        maps = torch.cat([F.conv2d(x, *args(k+'_output')) for k in ('pos','cos','sin','width')], 1)
        q, c, s, width = maps[0].cpu().numpy()
        blur = lambda a: cv2.GaussianBlur(a, (0, 0), 2)
        return blur(q), np.arctan2(blur(s), blur(c))/2, blur(width)*150

    @torch.inference_mode()
    def detect(self, rgb, depth, k, locate=False):
        h, w = depth.shape
        overlay = rgb.copy()
        self.segmentation = rgb.copy()
        info = {'label': self.label}
        if self.label == 'blue_can':
            masks = list((distant_blue_masks if locate else blue_can_caps)(rgb, depth, k))
            if len(masks) != 1:
                return overlay, dict(info, reason='ambiguous_target' if masks else 'no_target')
            mask = masks[0]
            self.segmentation[mask>0] = (0, 200, 180)
            info['method'] = 'blue_can'
        else:
            result = self.seg.predict(rgb[:, :, ::-1].copy(), classes=[self.cls],
                                      conf=self.grasp_confidence,
                                      imgsz=960, device=self.device, verbose=False, retina_masks=True)[0]
            # Only distant localization may retry a central crop.
            region = np.s_[:, :]
            if locate and result.masks is None:
                half = min(h,w)//4
                region = np.s_[h//2-half:h//2+half, w//2-half:w//2+half]
                result = self.seg.predict(rgb[region][:,:,::-1].copy(), classes=[self.cls], conf=self.grasp_confidence,
                                          imgsz=960, device=self.device, verbose=False, retina_masks=True)[0]
                info['center_crop'] = True
            if result.masks is None:
                return overlay, dict(info, reason='no_target')
            self.segmentation[region] = cv2.cvtColor(result.plot(boxes=True, masks=True), cv2.COLOR_BGR2RGB)
            if len(result.boxes) != 1:
                return overlay, dict(info, reason='ambiguous_target')
            patch = result.masks.data[0].cpu().numpy().astype('uint8')
            if info.get('center_crop') and (patch[[0,-1],:].any() or patch[:,[0,-1]].any()):
                return overlay, dict(info, reason='truncated_mask')
            mask = np.zeros((h,w), dtype='uint8')
            mask[region] = patch
            info['confidence'] = float(result.boxes.conf[0])
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(overlay, contours, -1, (0, 230, 255), 2)
        x, y, bw, bh = cv2.boundingRect(mask)
        if self.label == 'blue_can' and not locate:
            width_m = bw*np.median(depth[mask>0])/k[0]
            if not .032 <= width_m <= .078:
                return overlay, dict(info, reason='invalid_can_width')
        if min(x, y, w-x-bw, h-y-bh) < 2:
            return overlay, dict(info, reason='truncated_mask')
        if locate:
            interior = cv2.erode(mask, np.ones((3,3),'uint8')).astype(bool)
            yy, xx = np.nonzero(interior & np.isfinite(depth) & (depth > .25) & (depth < 1.6))
            if len(xx) < max(20, .65*interior.sum()):
                return overlay, dict(info, reason='insufficient_depth')
            z = depth[yy,xx].astype(float)
            pts = np.column_stack(((xx-k[2])*z/k[0], (yy-k[5])*z/k[4], z))
            center = np.median(pts, axis=0)
            if np.median(np.abs(z-center[2])) > .06:
                return overlay, dict(info, reason='inconsistent_depth')
            cv2.drawMarker(overlay, (int(np.median(xx)), int(np.median(yy))), (255,80,0))
            return overlay, dict(info, reason='located', object_xyz_m=center.tolist())
        # Keep metric scale through a square crop; exclude out-of-range depth
        # from *candidates*, even when filling holes for the convolution.
        # Preserve the grasp network's metric field of view near the 0.61 m
        # reference depth. YOLO still sees the full frame.
        target_z = depth[(mask > 0) & np.isfinite(depth) & (depth >= .175) & (depth <= 1.5)]
        if not target_z.size:
            return overlay, dict(info, reason='insufficient_depth')
        reference = round(300*.61/max(.61,float(np.median(target_z))))
        side = min(h, w, max(210, reference, 4*max(bw,bh)))
        x0 = min(w-side, max(0, x+(bw-side)//2))
        y0 = min(h-side, max(0, y+(bh-side)//2))
        roi = np.s_[y0:y0+side, x0:x0+side]
        z = depth[roi].copy()
        good = np.isfinite(z) & (z >= .175) & (z <= 1.5)
        interior = cv2.erode(mask[roi], np.ones((7,7), 'uint8')).astype(bool)
        if (good & interior).sum() < max(30, .6*interior.sum()):
            return overlay, dict(info, reason='insufficient_depth')
        z[~good] = 0.
        if not good.all():
            z = cv2.inpaint(z, (~good).astype('uint8'), 2, cv2.INPAINT_NS)
        q, angle, width = self.network(cv2.resize(z, (300,300), interpolation=cv2.INTER_AREA))
        scale = side/300
        yy, xx = np.indices(q.shape)
        ix = ((xx+.5)*scale).astype(int)
        iy = ((yy+.5)*scale).astype(int)
        fx, fy = k[0], k[4]
        # GG-CNN angle is CCW in pixel coordinates with V pointing down.
        du, dv = np.cos(angle), -np.sin(angle)
        valid = interior[iy,ix] & np.isfinite(q) & (q > 0) & np.isfinite(width) & (width > 0) & np.isfinite(angle)
        # Both jaws must clear the silhouette, not just the grasp midpoint.
        # Reject instead of silently clipping a wide prediction to 80 mm.
        expanded = cv2.dilate(mask, np.ones((3,3), 'uint8'))
        for sign in (-1, 1):
            rr, cc = np.where(valid)
            half = sign*width[rr,cc]*scale/2
            ex = np.rint(x0+ix[rr,cc]+half*du[rr,cc]).astype(int)
            ey = np.rint(y0+iy[rr,cc]+half*dv[rr,cc]).astype(int)
            valid[rr,cc] = ((ex>=0) & (ex<w) & (ey>=0) & (ey<h) &
                            (expanded[ey.clip(0,h-1), ex.clip(0,w-1)] == 0))
        # Parallel jaws permit the full half-turn, including both endpoints.
        rolls = np.arctan2(dv/fy, du/fx)
        turns = np.abs((rolls + np.pi/2) % np.pi - np.pi/2)
        if valid.any() and not (valid & (turns <= self.roll_limit + 1e-7)).any():
            return overlay, dict(info, reason='no_roll_feasible_candidate')
        valid &= turns <= self.roll_limit + 1e-7
        valid &= q >= .30
        rr, cc = np.where(valid)
        has_depth = False
        # Anchor the score band to the best physically valid candidate.
        moments = cv2.moments(mask, binaryImage=True)
        if not moments['m00']:
            return overlay, dict(info, reason='no_target')
        mx, my = moments['m10']/moments['m00'], moments['m01']/moments['m00']
        best = selected = None
        nearest = math.inf
        for index in np.argsort(-q[rr,cc], kind='stable'):
            r, c = rr[index], cc[index]
            score = float(q[r,c])
            if best is not None and score < best[0] - .10 - 1e-7:
                break
            u, v = int(ix[r,c]+x0), int(iy[r,c]+y0)
            distance = math.hypot(u-mx, v-my)
            # Descending score order keeps the higher score on equal distances.
            if distance >= nearest:
                continue
            point = local_surface(depth, mask, u, v, k)
            if point is None:
                continue
            has_depth = True
            gap = float(width[r,c]*scale*point[2]*math.hypot(du[r,c]/fx, dv[r,c]/fy))
            if not 0 < gap <= .08:
                continue
            if best is None:
                best = score, u, v, math.degrees(float(turns[r,c])), distance
            nearest = distance
            selected = r, c, u, v, point, gap
        if selected is None:
            reason = 'insufficient_local_depth' if len(rr) and not has_depth else 'no_width_feasible_candidate'
            return overlay, dict(info, reason=reason)
        r, c, u, v, point, gap = selected
        info.update(best_score=best[0], best_uv=[best[1],best[2]], best_abs_roll_deg=best[3],
                    mask_center_uv=[mx,my], best_distance_px=best[4], selected_distance_px=nearest,
                    selection='center_preferred' if nearest < best[4] else 'best_quality')
        cv2.drawMarker(overlay, (round(mx), round(my)), (255,255,255), cv2.MARKER_CROSS, 13, 2)
        if nearest < best[4]:
            cv2.circle(overlay, (best[1], best[2]), 5, (255,105,0), 2)
        center = np.array([u,v])
        vec = np.array([du[r,c], dv[r,c]])
        for sign in (-1,1):
            end = center + sign*vec*width[r,c]*scale/2
            normal = np.array([-vec[1],vec[0]])*10
            cv2.line(overlay, tuple(center), tuple(end.round().astype(int)), (0,255,0), 2)
            cv2.line(overlay, tuple((end-normal).round().astype(int)),
                     tuple((end+normal).round().astype(int)), (0,255,0), 3)
        cv2.circle(overlay, (u,v), 4, (255,255,0), -1)
        # For optical +X=-tool Y, +Y=-tool Z. Relative rotation only, modulo pi.
        roll = math.atan2(float(dv[r,c])/fy, float(du[r,c])/fx)
        return overlay, dict(info, reason='candidate', u=u, v=v, score=float(q[r,c]),
                             surface_xyz_m=point, grasp_xyz_m=point, depth_method='masked_median_5x5',
                             opening_m=gap, angle_rad=float(angle[r,c]), delta_roll_rad=roll)
