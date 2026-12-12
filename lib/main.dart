import 'dart:async';
import 'dart:convert';
import 'dart:io';
import 'dart:math' as math;
import 'dart:typed_data';

import 'package:file_picker/file_picker.dart';
import 'package:flutter/material.dart';
import 'package:geolocator/geolocator.dart';
import 'package:image_picker/image_picker.dart';
import 'package:image/image.dart' as img;
import 'package:path_provider/path_provider.dart';
import 'package:shared_preferences/shared_preferences.dart';
import 'package:gal/gal.dart';

void main() => runApp(const ProgresivaApp());

class ProgresivaApp extends StatelessWidget {
  const ProgresivaApp({super.key});
  @override
  Widget build(BuildContext context) => MaterialApp(
        debugShowCheckedModeBanner: false,
        title: 'Progresiva GPS',
        theme: ThemeData(colorSchemeSeed: Colors.teal, useMaterial3: true),
        home: const HomePage(),
      );
}

class AxisPoint {
  final double lat, lon;
  const AxisPoint(this.lat, this.lon);
  Map<String, dynamic> toJson() => {'lat': lat, 'lon': lon};
  factory AxisPoint.fromJson(Map<String, dynamic> j) =>
      AxisPoint((j['lat'] as num).toDouble(), (j['lon'] as num).toDouble());
}

class RoadAxis {
  final String id, name;
  final double startMeters, maxDistanceMeters;
  final bool reversed, enabled;
  final List<AxisPoint> points;
  const RoadAxis({required this.id, required this.name, required this.startMeters,
    required this.maxDistanceMeters, required this.reversed, required this.enabled,
    required this.points});
  RoadAxis copyWith({bool? enabled}) => RoadAxis(id: id, name: name,
      startMeters: startMeters, maxDistanceMeters: maxDistanceMeters,
      reversed: reversed, enabled: enabled ?? this.enabled, points: points);
  Map<String, dynamic> toJson() => {'id': id, 'name': name, 'startMeters': startMeters,
    'maxDistanceMeters': maxDistanceMeters, 'reversed': reversed, 'enabled': enabled,
    'points': points.map((e) => e.toJson()).toList()};
  factory RoadAxis.fromJson(Map<String, dynamic> j) => RoadAxis(
    id: j['id'], name: j['name'], startMeters: (j['startMeters'] as num).toDouble(),
    maxDistanceMeters: (j['maxDistanceMeters'] as num).toDouble(),
    reversed: j['reversed'] ?? false, enabled: j['enabled'] ?? true,
    points: (j['points'] as List).map((e) => AxisPoint.fromJson(Map<String,dynamic>.from(e))).toList());
}

class ProjectionResult {
  final RoadAxis axis;
  final double chainageMeters, offsetMeters;
  final AxisPoint projected;
  const ProjectionResult(this.axis, this.chainageMeters, this.offsetMeters, this.projected);
}

class AxisMath {
  static const double earthRadius = 6371008.8;
  static double _rad(double d) => d * math.pi / 180;
  static ({double x, double y}) _xy(AxisPoint p, double lat0, double lon0) {
    final x = earthRadius * _rad(p.lon - lon0) * math.cos(_rad(lat0));
    final y = earthRadius * _rad(p.lat - lat0);
    return (x: x, y: y);
  }
  static AxisPoint _ll(double x, double y, double lat0, double lon0) => AxisPoint(
    lat0 + y / earthRadius * 180 / math.pi,
    lon0 + x / (earthRadius * math.cos(_rad(lat0))) * 180 / math.pi);
  static double length(List<AxisPoint> pts) {
    double s = 0;
    for (var i=0;i<pts.length-1;i++) {
      final b = _xy(pts[i+1], pts[i].lat, pts[i].lon);
      s += math.sqrt(b.x*b.x+b.y*b.y);
    }
    return s;
  }
  static ProjectionResult? project(RoadAxis axis, AxisPoint gps) {
    if (!axis.enabled || axis.points.length < 2) return null;
    double best = double.infinity, alongBest = 0, accumulated = 0;
    AxisPoint? snapped;
    for (var i=0;i<axis.points.length-1;i++) {
      final a = axis.points[i];
      final b = axis.points[i+1];
      final bv = _xy(b, a.lat, a.lon);
      final pv = _xy(gps, a.lat, a.lon);
      final len2 = bv.x*bv.x + bv.y*bv.y;
      if (len2 == 0) continue;
      final t = ((pv.x*bv.x + pv.y*bv.y)/len2).clamp(0.0, 1.0);
      final qx = bv.x*t, qy = bv.y*t;
      final dx = pv.x-qx, dy = pv.y-qy;
      final d = math.sqrt(dx*dx+dy*dy);
      final seg = math.sqrt(len2);
      if (d < best) { best=d; alongBest=accumulated+seg*t; snapped=_ll(qx,qy,a.lat,a.lon); }
      accumulated += seg;
    }
    if (snapped == null) return null;
    final total = accumulated;
    final distanceFromOrigin = axis.reversed ? total-alongBest : alongBest;
    return ProjectionResult(axis, axis.startMeters+distanceFromOrigin, best, snapped);
  }
}

class GpxReaderLite {
  static List<AxisPoint> parse(Uint8List bytes) {
    final xml = utf8.decode(bytes, allowMalformed: true);
    final re = RegExp(r'''<(?:\w+:)?(?:trkpt|rtept)\b[^>]*?lat=["\']([^"\']+)["\'][^>]*?lon=["\']([^"\']+)["\'][^>]*?>''', caseSensitive: false);
    final points = <AxisPoint>[];
    for (final m in re.allMatches(xml)) {
      final lat = double.tryParse(m.group(1)!); final lon = double.tryParse(m.group(2)!);
      if (lat != null && lon != null && lat.abs()<=90 && lon.abs()<=180) points.add(AxisPoint(lat,lon));
    }
    if (points.length < 2) throw const FormatException('El GPX no contiene al menos dos trkpt/rtept válidos.');
    return points;
  }
}

class UtmConverter {
  static const double a = 6378137.0;
  static const double eccSquared = 0.00669438;
  static const double k0 = 0.9996;

  static String getUtmString(double lat, double lon) {
    final zone = ((lon + 180) / 6).floor() + 1;
    final lonOrigin = (zone - 1) * 6 - 180 + 3; 
    
    final latRad = lat * math.pi / 180;
    final lonRad = lon * math.pi / 180;
    final lonOriginRad = lonOrigin * math.pi / 180;

    final double ep2 = eccSquared / (1 - eccSquared);
    final double sinLat = math.sin(latRad);
    final double cosLat = math.cos(latRad);
    final double tanLat = math.tan(latRad);

    final double N = a / math.sqrt(1 - eccSquared * sinLat * sinLat);
    final double T = tanLat * tanLat;
    final double C = ep2 * cosLat * cosLat;
    final double A = cosLat * (lonRad - lonOriginRad);

    final double M = a * ((1 - eccSquared / 4 - 3 * eccSquared * eccSquared / 64 - 5 * eccSquared * eccSquared * eccSquared / 256) * latRad
        - (3 * eccSquared / 8 + 3 * eccSquared * eccSquared / 32 + 45 * eccSquared * eccSquared * eccSquared / 1024) * math.sin(2 * latRad)
        + (15 * eccSquared * eccSquared / 256 + 45 * eccSquared * eccSquared * eccSquared / 1024) * math.sin(4 * latRad)
        - (35 * eccSquared * eccSquared * eccSquared / 3072) * math.sin(6 * latRad));

    final double easting = k0 * N * (A + (1 - T + C) * A * A * A / 6
        + (5 - 18 * T + T * T + 72 * C - 58 * ep2) * A * A * A * A * A / 120) + 500000.0;

    double northing = k0 * (M + N * tanLat * (A * A / 2 + (5 - T + 9 * C + 4 * C * C) * A * A * A * A / 24
        + (61 - 58 * T + T * T + 600 * C - 330 * ep2) * A * A * A * A * A * A / 720));
    
    if (lat < 0) northing += 10000000.0;

    return 'UTM: ${easting.toStringAsFixed(0)} E / ${northing.toStringAsFixed(0)} N';
  }
}

class HomePage extends StatefulWidget { const HomePage({super.key}); @override State<HomePage> createState()=>_HomePageState(); }
class _HomePageState extends State<HomePage> {
  final List<RoadAxis> axes=[];
  StreamSubscription<Position>? sub;
  Position? position;
  ProjectionResult? result;
  String status='Cargá un eje GPX para comenzar';
  bool tracking=false;

  @override void initState(){ super.initState(); _load(); }
  @override void dispose(){ sub?.cancel(); super.dispose(); }
  Future<void> _load() async { final p=await SharedPreferences.getInstance(); final raw=p.getString('axes'); if(raw!=null){ axes.addAll((jsonDecode(raw) as List).map((e)=>RoadAxis.fromJson(Map<String,dynamic>.from(e)))); if(mounted)setState((){}); } }
  Future<void> _save() async { final p=await SharedPreferences.getInstance(); await p.setString('axes', jsonEncode(axes.map((e)=>e.toJson()).toList())); }
  String _fmt(double m){ final rounded=m.round(); final km=rounded~/1000; final rem=rounded%1000; return '$km+${rem.toString().padLeft(3,'0')}'; }

  Future<void> _importGpx() async {
    final picked = await FilePicker.pickFiles(type: FileType.custom, allowedExtensions: ['gpx']);
    if (picked == null || picked.isEmpty || picked.first.path == null) return;
    try {
      final file = File(picked.first.path!);
      final bytes = await file.readAsBytes();
      final pts = GpxReaderLite.parse(bytes);
      
      if(!mounted)return;
      final data=await showDialog<_AxisFormData>(context:context,builder:(_)=>AxisDialog(defaultName:picked.first.name.replaceAll(RegExp(r'\.gpx$',caseSensitive:false),'')));
      if(data==null)return;
      axes.add(RoadAxis(id:DateTime.now().microsecondsSinceEpoch.toString(),name:data.name,startMeters:data.start,
        maxDistanceMeters:data.radius,reversed:data.reversed,enabled:true,points:pts));
      await _save(); if(mounted)setState(()=>status='Eje cargado: ${data.name}');
    } catch(e){ if(mounted) ScaffoldMessenger.of(context).showSnackBar(SnackBar(content:Text('No se pudo cargar: $e'))); }
  }

  Future<void> _takePhoto() async {
    if (position == null) {
      ScaffoldMessenger.of(context).showSnackBar(const SnackBar(content: Text('Primero iniciá la ubicación GPS.')));
      return;
    }
    try {
      final picker = ImagePicker();
      final XFile? photo = await picker.pickImage(source: ImageSource.camera);
      if (photo == null) return;

      final bytes = await photo.readAsBytes();
      img.Image? image = img.decodeImage(bytes);
      if (image == null) return;

      final now = DateTime.now();
      final dateStr = '${now.day.toString().padLeft(2, '0')}/${now.month.toString().padLeft(2, '0')}/${now.year}';
      final timeStr = '${now.hour.toString().padLeft(2, '0')}:${now.minute.toString().padLeft(2, '0')}:${now.second.toString().padLeft(2, '0')}';
      final progStr = result != null ? 'Prog: ${_fmt(result!.chainageMeters)}' : 'Prog: ---';
      final utmStr = UtmConverter.getUtmString(position!.latitude, position!.longitude);

      // 1. Creamos un lienzo base (pequeño) para el texto
      final int baseW = 400;
      final int baseH = 90;
      final overlay = img.Image(width: baseW, height: baseH, numChannels: 4);
      img.fill(overlay, color: img.ColorRgba8(0, 0, 0, 150)); // Fondo negro semitransparente

      final white = img.ColorRgb8(255, 255, 255);
      img.drawString(overlay, '$dateStr  $timeStr', font: img.arial24, x: 10, y: 5, color: white);
      img.drawString(overlay, progStr, font: img.arial24, x: 10, y: 35, color: white);
      img.drawString(overlay, utmStr, font: img.arial24, x: 10, y: 65, color: white);

      // 2. Agrandamos ese lienzo 4 veces (Aumentar tamaño de letra)
      final scaledOverlay = img.copyResize(
        overlay, 
        width: baseW * 4, 
        height: baseH * 4, 
        interpolation: img.Interpolation.nearest // Mantiene el texto nítido
      );

      // 3. Calculamos la posición (esquina inferior izquierda)
      final int startX = 10;
      final int startY = math.max(10, image.height - scaledOverlay.height - 10);

      // 4. Pegamos el texto gigante sobre la foto
      img.compositeImage(image, scaledOverlay, dstX: startX, dstY: startY);

      final dir = await getTemporaryDirectory();
      final path = '${dir.path}/progresiva_${DateTime.now().millisecondsSinceEpoch}.jpg';
      final newFile = File(path);
      await newFile.writeAsBytes(img.encodeJpg(image));

      await Gal.putImage(path);

      if (mounted) {
        ScaffoldMessenger.of(context).showSnackBar(
          const SnackBar(
            content: Text('¡Foto guardada en la Galería con éxito!'),
            duration: Duration(seconds: 3),
          ),
        );
      }
    } catch (e) {
      if (mounted) {
        ScaffoldMessenger.of(context).showSnackBar(SnackBar(content: Text('Error al tomar foto: $e')));
      }
    }
  }

  Future<bool> _permission() async {
    if(!await Geolocator.isLocationServiceEnabled()){ setState(()=>status='Activá la ubicación del teléfono'); return false; }
    var p=await Geolocator.checkPermission();
    if(p==LocationPermission.denied) p=await Geolocator.requestPermission();
    if(p==LocationPermission.denied || p==LocationPermission.deniedForever){ setState(()=>status='Permiso de ubicación denegado'); return false; }
    return true;
  }
  Future<void> _toggleTracking() async {
    if(tracking){ await sub?.cancel(); setState(()=>tracking=false); return; }
    if(axes.where((e)=>e.enabled).isEmpty){ setState(()=>status='EJE INEXISTENTE: no hay ejes activos cargados'); return; }
    if(!await _permission())return;
    setState((){tracking=true;status='Buscando posición...';});
    const settings=LocationSettings(accuracy:LocationAccuracy.bestForNavigation,distanceFilter:2);
    sub=Geolocator.getPositionStream(locationSettings:settings).listen(_onPosition,onError:(e){setState(()=>status='Error GPS: $e');});
  }
  void _onPosition(Position p){
    ProjectionResult? best;
    final gps=AxisPoint(p.latitude,p.longitude);
    for(final a in axes){ final r=AxisMath.project(a,gps); if(r!=null && (best==null || r.offsetMeters<best.offsetMeters))best=r; }
    setState((){position=p;if(best==null || best!.offsetMeters>best!.axis.maxDistanceMeters){result=null;status='EJE INEXISTENTE';}else{result=best;status=p.accuracy>25?'Precisión GPS baja':'Ubicación válida';}});
  }

  @override Widget build(BuildContext context){
    return Scaffold(appBar:AppBar(title:const Text('Progresiva GPS'),actions:[IconButton(onPressed:_importGpx,icon:const Icon(Icons.upload_file),tooltip:'Cargar GPX')]),
      body:ListView(padding:const EdgeInsets.all(16),children:[
        Card(color:result==null?Theme.of(context).colorScheme.surfaceContainerHighest:Theme.of(context).colorScheme.primaryContainer,
          child:Padding(padding:const EdgeInsets.all(20),child:Column(children:[
            Text(result==null?'---+---':_fmt(result!.chainageMeters),style:Theme.of(context).textTheme.displayMedium?.copyWith(fontWeight:FontWeight.bold)),
            const SizedBox(height:8),Text(status,style:Theme.of(context).textTheme.titleMedium,textAlign:TextAlign.center),
            if(result!=null)...[const Divider(height:28),Text('Eje: ${result!.axis.name}'),Text('Distancia al eje: ${result!.offsetMeters.toStringAsFixed(1)} m')],
            if(position!=null)Text('Precisión GPS: ±${position!.accuracy.toStringAsFixed(1)} m'),
          ]))),
        const SizedBox(height:12),
        Row(
          children: [
            Expanded(
              child: FilledButton.icon(onPressed:_toggleTracking,icon:Icon(tracking?Icons.stop:Icons.gps_fixed),label:Text(tracking?'Detener':'Iniciar ubicación')),
            ),
            const SizedBox(width: 8),
            Expanded(
              child: FilledButton.tonalIcon(onPressed:_takePhoto,icon:const Icon(Icons.camera_alt),label:const Text('Sacar Foto')),
            ),
          ],
        ),
        const SizedBox(height:20),Row(mainAxisAlignment:MainAxisAlignment.spaceBetween,children:[Text('Ejes cargados',style:Theme.of(context).textTheme.titleLarge),TextButton.icon(onPressed:_importGpx,icon:const Icon(Icons.add),label:const Text('Añadir'))]),
        if(axes.isEmpty)const Card(child:Padding(padding:EdgeInsets.all(18),child:Text('Todavía no hay ejes. Importá un archivo GPX y asignale su progresiva inicial.'))),
        ...axes.map((a)=>Card(child:ListTile(title:Text(a.name),subtitle:Text('Inicio ${_fmt(a.startMeters)} · Radio ${a.maxDistanceMeters.toStringAsFixed(0)} m · ${a.points.length} puntos'),
          leading:Switch(value:a.enabled,onChanged:(v)async{final i=axes.indexOf(a);axes[i]=a.copyWith(enabled:v);await _save();setState((){});}),
          trailing:IconButton(icon:const Icon(Icons.delete_outline),onPressed:()async{axes.remove(a);await _save();setState(()=>result=null);})))),
      ]),floatingActionButton:FloatingActionButton.extended(onPressed:_importGpx,icon:const Icon(Icons.route),label:const Text('Cargar GPX')));
  }
}

class _AxisFormData { final String name; final double start,radius; final bool reversed; const _AxisFormData(this.name,this.start,this.radius,this.reversed); }
class AxisDialog extends StatefulWidget { final String defaultName; const AxisDialog({super.key,required this.defaultName}); @override State<AxisDialog> createState()=>_AxisDialogState(); }
class _AxisDialogState extends State<AxisDialog>{ late final TextEditingController name=TextEditingController(text:widget.defaultName); final prog=TextEditingController(text:'171+000'); final radius=TextEditingController(text:'300'); bool reversed=false; String? error;
  double? _parseProgressive(String s){ final clean=s.trim().replaceAll(' ','').replaceAll(',','.'); if(clean.contains('+')){final parts=clean.split('+'); if(parts.length!=2)return null; final km=double.tryParse(parts[0]);final m=double.tryParse(parts[1]);if(km==null||m==null)return null;return km*1000+m;} return double.tryParse(clean); }
  @override Widget build(BuildContext context)=>AlertDialog(title:const Text('Configurar eje'),content:SingleChildScrollView(child:Column(mainAxisSize:MainAxisSize.min,children:[TextField(controller:name,decoration:const InputDecoration(labelText:'Nombre del eje')),TextField(controller:prog,decoration:const InputDecoration(labelText:'Progresiva inicial',hintText:'171+000')),TextField(controller:radius,keyboardType:TextInputType.number,decoration:const InputDecoration(labelText:'Radio máximo (m)')),SwitchListTile(contentPadding:EdgeInsets.zero,title:const Text('Invertir sentido del GPX'),value:reversed,onChanged:(v)=>setState(()=>reversed=v)),if(error!=null)Text(error!,style:TextStyle(color:Theme.of(context).colorScheme.error))])),actions:[TextButton(onPressed:()=>Navigator.pop(context),child:const Text('Cancelar')),FilledButton(onPressed:(){final p=_parseProgressive(prog.text);final r=double.tryParse(radius.text.replaceAll(',','.'));if(name.text.trim().isEmpty||p==null||r==null||r<=0){setState(()=>error='Revisá el nombre, la progresiva y el radio.');return;}Navigator.pop(context,_AxisFormData(name.text.trim(),p,r,reversed));},child:const Text('Guardar'))]);
}
