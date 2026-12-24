import Foundation
import CoreLocation

class ScanData: NSObject, ObservableObject, CLLocationManagerDelegate {
    var date: Date
    var fileName: String
    var lidarData: Data
    var fileSize: String
    var points: Int
    var project: String
    
    var info: ScanInfo {
        return ScanInfo(
            fileName: fileName,
            project: project,
            date: date,
            fileSize: fileSize,
            points: points
        )
    }

    private let locationManager = CLLocationManager()
    private var currentLocation: CLLocation?
    private var completion: ((String) -> Void)?

    init(date: Date, fileName: String, lidarData: Data, fileSize: String, points: Int, project: String) {
        self.date = date
        self.fileName = fileName
        self.lidarData = lidarData
        self.fileSize = fileSize
        self.points = points
        self.project = project
        super.init()
        locationManager.delegate = self
        locationManager.desiredAccuracy = kCLLocationAccuracyBest
        locationManager.requestWhenInUseAuthorization()

        // 디버그 로그 추가
        print("Initializing ScanData with fileName: \(fileName), project: \(project), fileSize: \(fileSize), initial points: \(points)")
        
        // 포인트 개수를 계산하여 저장
        self.points = self.calculatePointCount(from: lidarData)
        print("Calculated Points: \(self.points)") // 디버그 로그 추가
    }

    private func calculatePointCount(from data: Data) -> Int {
        guard let content = String(data: data, encoding: .utf8) else {
            print("LiDAR 데이터를 문자열로 변환하는데 실패했습니다.")
            return 0
        }

        // 예전 코드는 PLY 전체 내용을 콘솔에 찍고(8백만 점이면 수백 MB),
        // 모든 줄을 배열로 만든 뒤 점마다 print를 호출했다. 저장이 수십 초 느려지고
        // 메모리도 두 배로 들었다. 이제 헤더 이후를 줄 단위로 흘려보며 개수만 센다.
        guard let headerEnd = content.range(of: "end_header") else {
            print("Total Parsed Points: 0")
            return 0
        }
        var points = 0
        String(content[headerEnd.upperBound...]).enumerateLines { line, _ in
            if line.split(separator: " ").count >= 3 {
                points += 1
            }
        }
        print("Total Parsed Points: \(points)")
        return points
    }

    func rename(to newFileName: String) {
        self.fileName = newFileName
    }

    func generateFileName(completion: @escaping (String) -> Void) {
        self.completion = completion
        locationManager.requestLocation()
    }

    func locationManager(_ manager: CLLocationManager, didUpdateLocations locations: [CLLocation]) {
        if let location = locations.first {
            currentLocation = location
            createFileName()
        }
    }

    func locationManager(_ manager: CLLocationManager, didFailWithError error: Error) {
        print("위치 정보를 가져오는데 실패했습니다: \(error.localizedDescription)")
        createFileName()
    }

    private func createFileName() {
        let dateFormatter = DateFormatter()
        dateFormatter.dateFormat = "yyyy-MM-dd_HH-mm-ss"
        let currentTime = dateFormatter.string(from: Date())

        var locationString = "UnknownLocation"
        if let location = currentLocation {
            let latitude = location.coordinate.latitude
            let longitude = location.coordinate.longitude
            locationString = "\(latitude)_\(longitude)"
        }

        let fileName = "\(locationString)-\(currentTime)"
        completion?(fileName)
    }
}
